"""Exercise the production result batching with deterministic TCP peripherals."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
SOURCE = ROOT / 'firmware/common/src'


class OpenLoopTransportTest(unittest.TestCase):
    def test_batches_without_losing_live_or_final_partial_results(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / 'freertos').mkdir()
            (path / 'freertos/FreeRTOS.h').write_text('#pragma once\n')
            (path / 'freertos/queue.h').write_text(
                '#pragma once\nusing QueueHandle_t=void*;\n'
                'inline void* xQueueCreate(unsigned,unsigned) {return nullptr;}\n')
            (path / 'ArduinoOTA.h').write_text('#pragma once\n')
            (path / 'Arduino.h').write_text(r'''
#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
using std::min;
using std::max;
inline uint32_t testMillis=0;
inline uint32_t millis() {return testMillis;}
inline uint32_t micros() {return 0;}
inline void delay(unsigned) {}
''')
            (path / 'WiFi.h').write_text(r'''
#pragma once
#include "Arduino.h"
struct Address {std::string toString() {return "test";}};
class WiFiClient {
public:
  bool online=true;
  size_t maximumWrite=10000;
  std::vector<uint8_t> bytes;
  size_t write(const uint8_t* data,size_t count) {
    ++testMillis;
    count=min(count,maximumWrite);
    bytes.insert(bytes.end(),data,data+count);
    return count;
  }
  bool connected() {return online;}
  int available() {return 0;}
  int read() {return -1;}
  int read(uint8_t*,size_t) {return 0;}
  void stop() {}
  void setNoDelay(bool) {}
  Address remoteIP() {return {};}
  unsigned remotePort() {return 0;}
  explicit operator bool() const {return online;}
};
struct WiFiServer {};
struct Wifi {int status() {return 3;} int RSSI() {return -50;}};
inline Wifi WiFi;
''')
            (path / 'test.cpp').write_text(r'''
#include "Arduino.h"
#include "WiFi.h"
#include <cassert>
#include <cstdarg>
#include <cstdio>
#define SYS_ID_WIFI_SSID "test"
#define SYS_ID_WIFI_PASSWORD "test"
#define SYS_ID_WIFI_HOSTNAME "test"
#define SYS_ID_TCP_PORT 4210
#define OPEN_LOOP_CHANNEL_CONTRACT_BYTES 0
#define private public
#include "OpenLoopCommandServer.h"
#undef private
std::vector<std::string> logMessages;
FirmwareLog& FirmwareLog::instance() {static FirmwareLog log; return log;}
void FirmwareLog::printf(const char* format, ...) {
  char message[320];
  va_list arguments;
  va_start(arguments,format);
  vsnprintf(message,sizeof(message),format,arguments);
  va_end(arguments);
  logMessages.emplace_back(message);
}
struct Runner {
  using Command=uint16_t;
  using Sample=uint16_t;
  std::vector<Sample> queue;
  size_t getReadableResultCount() {return queue.size();}
  bool popResult(Sample& sample) {
    if(queue.empty()) return false;
    sample=queue.front();queue.erase(queue.begin());return true;
  }
};
struct Codec {
  static constexpr size_t serializedResultSize=2;
  static size_t serializeResult(uint8_t* bytes, uint16_t sample) {
    bytes[0]=sample & 255;bytes[1]=sample >> 8;return 2;
  }
};
int main() {
  Runner runner;
  OpenLoopCommandServer<Runner,Codec> server;
  server.experimentRunner=&runner;
  WiFiClient client;
  uint32_t sent=0;
  // At 300 Hz, polling every sample must not issue hundreds of tiny writes.
  for(uint16_t sample=0; sample<70; ++sample) {
    runner.queue.push_back(sample);
    assert(server.sendReadableResults(client,70,70,sent));
    if(sample<31) assert(client.bytes.empty());
  }
  assert(sent==70 && runner.queue.empty() && server.writeCallCount==3);
  assert(logMessages.size()==3);
  assert(logMessages.front()=="[SYSID] result_batch start_ms=0 end_ms=1 submitted_samples=32 batch_samples=32\n");
  assert(logMessages.back()=="[SYSID] result_batch start_ms=2 end_ms=3 submitted_samples=70 batch_samples=6\n");
  for(size_t sample=0; sample<70; ++sample) {
    assert(client.bytes[2*sample]==sample && client.bytes[2*sample+1]==0);
  }
  // A live host may have supplied fewer than a full batch of commands.
  client.bytes.clear();sent=0;
  runner.queue={100,101,102};
  assert(server.sendReadableResults(client,1000,3,sent));
  assert(sent==3 && client.bytes.size()==6);
  // A run shorter than a batch still completes, including partial TCP writes.
  client.bytes.clear();sent=0;client.maximumWrite=1;
  runner.queue={200,201,202,203,204};
  assert(server.sendReadableResults(client,5,5,sent));
  assert(sent==5 && client.bytes.size()==10);
  assert(logMessages.back()=="[SYSID] result_batch start_ms=4 end_ms=14 submitted_samples=5 batch_samples=5\n");
  for(size_t sample=0; sample<5; ++sample) assert(client.bytes[2*sample]==200+sample);
  // Do not block waiting for a batch when no accepted commands remain.
  assert(server.sendReadableResults(client,1000,5,sent));
  assert(sent==5);
  assert(logMessages.size()==5);
}
''')
            binary = path / 'test'
            subprocess.run(['c++', '-std=c++17', '-I', str(path), '-I', str(SOURCE),
                            str(path / 'test.cpp'), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
