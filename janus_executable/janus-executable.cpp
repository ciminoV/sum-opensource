/*
 * [2024] SubSeaPulse SRL 
 * All Rights Reserved.
 * 
 * Authors Filippo Campagnaro  
*/
// This is free software: you can redistribute it and/or modify it        *
// under the terms of the GNU General Public License version 3 as         *
// published by the Free Software Foundation.                             *
//                                                                        *
// This program is distributed in the hope that it will be useful, but    *
// WITHOUT ANY WARRANTY; without even the implied warranty of FITNESS     *
// FOR A PARTICULAR PURPOSE. See the GNU General Public License for       *
// more details.                                                          *
//                                                                        *
// You should have received a copy of the GNU General Public License      *
// along with this program. If not, see <http://www.gnu.org/licenses/>.   *

#include <iostream>
#include "tcp-stream.h"
#include "alsastream.h"
#include "janus-wrapper.h"
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <string.h>
#include <unistd.h>
#include <iostream>
#include <chrono>
#include <thread>
#include <memory>
#include <gpio.h>
#include <signal.h>

/** largest cargo of any supported plugin */
static const unsigned int TX_MAX_CARGO_BYTES = 480;

/** maximum absolute gain for amp output (hw-dependent) */
const float MAX_ABS_GAIN = 0.38;

/** port of the socket used to exchange data with the users */
const int SOCKPORT = 55555;  
/** 
  * When true it ignores the samples received when the modem is transmitting, 
  * so it becomes half duplex.
 */
bool half_duplex{true}; 
bool mac_enabled{false}; /**< when true it adds mac info*/
std::atomic<bool> exit_tx_rx{false}; /**< shared flag to terminate the threads */
std::shared_ptr<ConcBuffer> rx_buffer = std::make_shared<ConcBuffer>(); /**< buffer containing decoded JANUS data */ 
std::shared_ptr<ConcBuffer> tx_buffer = std::make_shared<ConcBuffer>(); /**< buffer containing packets received from the socket to be transmitted */
/** 
  * Shared flag to check if the modem is transmitting. 
  * It has an effect only with half_duplex option enabled. 
 */
std::atomic<bool> transmitting{false}; 

TcpStream server{SOCKPORT}; /**< socket used to exchange data with the users */
std::shared_ptr<AlsaStream> astream = nullptr; /**< Alsa object handler */
JanusWrapper janus; /**< Janus modulator/demodulator */
GPIO gpio; /**< GPIO object handler */

MacHdr my_hdr; /**< hdr with source and destination mac */

/**
 * transmission loop, where data received from the user via TCP socket
 * is pushed to a concurrent queue waiting to be transmitted.
 */
void tcpRxLoop() {
  while(!exit_tx_rx.load()) {
    std::shared_ptr<Chunk> tx_chunk = std::make_shared<Chunk>(TX_MAX_CARGO_BYTES);
    if(server.rx(tx_chunk)) {
            tx_buffer->push(tx_chunk);
    } 
  }
}

/**
 * transmission loop, where data in tx_buffer concurrent queue
 * is modulated with JANUS and transmitted via soundcard.
 */
void
txLoop()
{
    while (!exit_tx_rx.load()) {
        std::shared_ptr<Chunk> tx_chunk = nullptr;

        if (tx_buffer->wPop(tx_chunk)) {
            if (exit_tx_rx.load())
                break;

            if (mac_enabled)
                tx_chunk->addHeader(&my_hdr, sizeof(my_hdr));

            gpio.txrxSwitch(true);
            transmitting.store(true);

            if (janus.modulate(tx_chunk))
                astream->transmit(tx_chunk->getModulatedSamples()->samples);

            gpio.txrxSwitch(false);
            transmitting.store(false);
        }
    }
}

/**
 * loop that receive the samples from the audio interface and gives them to 
 * the demodulator
 */
void rxSamples()
{
  int num_rx_symbols = 4000;
  while(!exit_tx_rx.load()) {
    std::shared_ptr<Samples> samples = nullptr;
    if((samples = astream->receive(num_rx_symbols)) != nullptr // if pointer is valid
        && (!half_duplex || (half_duplex && !transmitting.load()))) { // and either half duplex is disabled or it is not transmitting
      janus.demodulate(samples);
    }
  }
}

/**
 * trivial helper
 */
void printHelp() {
  std::cout << "ERROR: we need either 0 (default) or 12 parameters:" << std::endl;
  std::cout << "sampling frequency (default: 96000)" << std::endl;
  std::cout << "centeral frequency (default: 11520)" << std::endl;
  std::cout << "bandwidth (default: 4160)" << std::endl;
  std::cout << "gain (default: 0.35, [0;1] range)" << std::endl;
  std::cout << "wake-up tones enabled (default: 0 = disabled, 1 = enabled) RECEPTION NOT SUPPORTED" << std::endl;
  std::cout << "half-duplex (default: 1 = enabled, 0 = disabled), when enabled the samples received while transmitting are discarded" << std::endl;
  std::cout << "MAC enabled (default: 0 = disabled, 1 = enabled)" << std::endl;
  std::cout << "source address (default: 1, range from 1 to 15), used only if MAC enabled" << std::endl;
  std::cout << "destination address (default: 0 (broadcast), range from 1 to 15), need MAC enabled" << std::endl;
  std::cout << "verbose (default: 0, range from 0 to 3)" << std::endl;
  std::cout << "class identifier (default: 16, either 16 or 11)" << std::endl;
  std::cout << "application type (default: 0)" << std::endl;
  std::cout << "chat coding (default: 0, range from 0 to 3), used only if class idientifier set to 11 (if app_type 1 only 0 and 1 valid values)" << std::endl;
  std::cout << "----------------------------------------------------------------" << std::endl;  
  std::cout << "example:" << std::endl;
  std::cout << "./janus_executable 96000 11520 4160 0.3 0 1 0 1 0 0 16 0 0" << std::endl;
  std::cout << "----------------------------------------------------------------" << std::endl; 
  std::cout << "Here the Janus bands:" << std::endl;
  std::cout << " - A: centeral frequency = 11520 bandwidth = 4160" << std::endl;
  std::cout << " - B: centeral frequency = 6000  bandwidth = 2600" << std::endl;
  std::cout << " - C: centeral frequency = 9700  bandwidth = 2600" << std::endl;
  std::cout << " - D: centeral frequency = 14080 bandwidth = 4160" << std::endl;
  std::cout << " - E: centeral frequency = 28000 bandwidth = 6500" << std::endl;
  std::cout << "NB: for band E you nedd a sampling frequency of 96000" << std::endl;
}

void
signalHandler(int signum)
{
  if (signum == SIGTERM || signum == SIGINT) {

    std::string dbg_msg = std::string("SIGNAL_RECEIVED::")
      + std::to_string(signum);
    std::cout << dbg_msg << std::endl;

    exit_tx_rx.store(true);
    rx_buffer->forceExit();
    return;

  } else {

    std::string err_msg = std::string("SIGNAL_RECEIVED::")
      + std::to_string(signum);
    std::cout << err_msg << std::endl;

    exit(EXIT_FAILURE);
  }
}

/**
 * main function
 */
int main(int argc, char* argv[])
{
  /**
   * signal handling
   */
  struct sigaction act;
  memset(&act, '\0', sizeof(act));
  act.sa_handler = SIG_IGN;

  if (sigaction(SIGPIPE, &act, NULL) < 0) {
    std::cerr << "SIGPIPE" << std::endl;
  }

  memset(&act, '\0', sizeof(act));
  act.sa_handler = &signalHandler;

  if (sigaction(SIGINT, &act, NULL) < 0) {
    std::cerr << "SIGINT" << std::endl;
  } else if (sigaction(SIGILL, &act, NULL) < 0) {
    std::cerr << "SIGILL" << std::endl;
  } else if (sigaction(SIGFPE, &act, NULL) < 0) {
    std::cerr << "SIGFPE" << std::endl;
  } else if (sigaction(SIGSEGV, &act, NULL) < 0) {
    std::cerr << "SIGSEGV" << std::endl;
  } else if (sigaction(SIGBUS, &act, NULL) < 0) {
    std::cerr << "SIGBUS" << std::endl;
  } else if (sigaction(SIGSYS, &act, NULL) < 0) {
    std::cerr << "SIGSYS" << std::endl;
  } else if (sigaction(SIGABRT, &act, NULL) < 0) {
    std::cerr << "SIGABRT" << std::endl;
  } else if (sigaction(SIGALRM, &act, NULL) < 0) {
    std::cerr << "SIGALRM" << std::endl;
  } else if (sigaction(SIGTERM, &act, NULL) < 0) {
    std::cerr << "SIGTERM" << std::endl;
  } else if (sigaction(SIGQUIT, &act, NULL) < 0) {
    std::cerr << "SIGQUIT" << std::endl;
  }


  /**
   * configure the parameters
   */
  int sampling_frequency = 96000;
  int center_frequency = 11520;
  int bandwidth = 4160;
  float tx_gain = 0.35;
  int wake_up_tones = 0;
  my_hdr.src_addr = 1;
  my_hdr.dest_addr = 0;
  unsigned int verbose = 0;
  unsigned int class_id = 16;
  unsigned int app_type = 0;
  unsigned int chat_coding = 0;
  if(argc == 14) {
    sampling_frequency = atoi(argv[1]);
    center_frequency = atoi(argv[2]);
    bandwidth = atoi(argv[3]);
    tx_gain = atof(argv[4]);
    if(tx_gain > 1) {
      std::cout << "provided tx_gain out of range, now set at 1" << std::endl;
      tx_gain = 1;
    }
    else if(tx_gain < 0) {
      std::cout << "provided negative tx_gain, now set at 0" << std::endl;
      tx_gain = 0;
    }
    wake_up_tones = atoi(argv[5]);
    if(wake_up_tones){
      printf("WARNING: RECEPTION OF WAKE-UP-TONES NOT SUPPORTED\n");
    }
    half_duplex = atoi(argv[6]);
    mac_enabled = atoi(argv[7]);
    my_hdr.src_addr = atoi(argv[8]);
    my_hdr.dest_addr = atoi(argv[9]);
    verbose = atoi(argv[10]);
    class_id = atoi(argv[11]);
    app_type = atoi(argv[12]);
	chat_coding = atoi(argv[13]);
  }
  else if(argc != 1) {
    printHelp();
    return -1;
  } 

  std::cout << "sampling_frequency = " << sampling_frequency 
    <<" center_frequency = " << center_frequency 
    <<" bandwidth = " << bandwidth << " tx_gain = " << tx_gain 
    << "wake_up_tones = " << wake_up_tones 
    <<" half_duplex = " << half_duplex
    <<" mac_enabled = " << mac_enabled
    <<" src_addr = " << (int)my_hdr.src_addr 
    << " dest_addr = " << (int)my_hdr.dest_addr
    << " class_id = " << (int)class_id
    << " app_type = " << (int)app_type
    << " chat_coding = " << (int)chat_coding
    << std::endl;
  /**
   * Open Alsa
   */
  astream = std::make_shared<AlsaStream>("default", sampling_frequency);
  astream->init();

  /**
   * Configure JANUS
   */
	// TODO: should check the return value
  janus.setJanusClassID(class_id);
  janus.setJanusApplicationType(app_type);
  janus.setChatCoding(chat_coding);
  janus.setSamplingFrequency(sampling_frequency);
  janus.setCarrierFrequency(center_frequency);
  janus.setBandwidth(bandwidth);
  janus.setTxGain(tx_gain * MAX_ABS_GAIN);  
  janus.setWakeUpTones(wake_up_tones);
  janus.setMacMode(mac_enabled);  
  /**
   * reception buffer shared between the demodulator (Janus receiver) and the 
   * loop that sends the received data to the user
   */
  janus.setRxBuffer(rx_buffer);
  janus.setVerbose(verbose);
  janus.janusSetup();

  /**
   * Start the thread running the the transmission loop
   */
  std::thread tcp_rx_thread(&tcpRxLoop);
  std::thread tx_thread(&txLoop);

  /**
   * Start the thread running the the loop that reads the samples 
   * and gives them to the demodulator
   */
  std::thread rx_samples_thread(&rxSamples);

  /**
   * rx loop that sends the received data to the user
   */
  MacHdr tx_hdr = {};
  while(!exit_tx_rx.load()) {
    std::shared_ptr<Chunk> rx_chunk = nullptr;
    if(rx_buffer->wPop(rx_chunk)){
      if(mac_enabled) {
        rx_chunk->deserializeHeader(&tx_hdr,sizeof(tx_hdr));
        if(tx_hdr.src_addr != my_hdr.src_addr) { // it is not self interference
          if(tx_hdr.dest_addr == BROADCAST_ADDRESS || tx_hdr.dest_addr == my_hdr.src_addr) {
            server.tx(rx_chunk);
          }
        }
      } else { // if MAC is disabled
        server.tx(rx_chunk);
      }
    }
  }
  server.quit();
  tx_buffer->forceExit();
  tcp_rx_thread.join();
  tx_thread.join();
  rx_samples_thread.join();
  exit(EXIT_SUCCESS);
}
