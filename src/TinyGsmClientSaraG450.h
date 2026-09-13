/**
 * @file       TinyGsmClientUBLOX.h
 * @author     Volodymyr Shymanskyy
 * @license    LGPL-3.0
 * @copyright  Copyright (c) 2016 Volodymyr Shymanskyy
 * @date       Nov 2016
 */

#ifndef TinyGsmClientUBLOX_h
#define TinyGsmClientUBLOX_h
//#pragma message("TinyGSM:  TinyGsmClientUBLOX")

//#define TINY_GSM_DEBUG Serial

#if !defined(TINY_GSM_RX_BUFFER)
  #define TINY_GSM_RX_BUFFER 64
#endif

#define TINY_GSM_MUX_COUNT 7
#define TINY_GSM_INVALID_MUX 255

#include "TinyGsmCommon.h"

#define GSM_NL "\r\n"
static const char GSM_OK[] TINY_GSM_PROGMEM = "OK" GSM_NL;
static const char GSM_ERROR[] TINY_GSM_PROGMEM = "ERROR" GSM_NL;
static const char GSM_CME_ERROR[] TINY_GSM_PROGMEM = GSM_NL "+CME ERROR:";

enum SimStatus {
  SIM_ERROR = 0,
  SIM_READY = 1,
  SIM_LOCKED = 2,
};

enum RegStatus {
  REG_UNREGISTERED = 0,
  REG_SEARCHING    = 2,
  REG_DENIED       = 3,
  REG_OK_HOME      = 1,
  REG_OK_ROAMING   = 5,
  REG_UNKNOWN      = 4,
};

enum SocketProtocol {TCP = 6, UDP = 17};

class TinyGsmSaraG450
{

public:

class GsmClient : public Client
{
  friend class TinyGsmSaraG450;
  typedef TinyGsmFifo<uint8_t, TINY_GSM_RX_BUFFER> RxFifo;

public:
  GsmClient() : at(NULL), mux(TINY_GSM_INVALID_MUX), protocol(TCP),
    sock_available(0), prev_check(0), sock_connected(false), got_data(false) {}

  GsmClient(const GsmClient&) = delete;
  GsmClient& operator=(const GsmClient&) = delete;

  GsmClient(TinyGsmSaraG450& modem, uint8_t mux = 0, SocketProtocol protocol = TCP) {
    init(&modem, mux, protocol);
  }

  bool init(TinyGsmSaraG450* modem, uint8_t mux = 0, SocketProtocol protocol = TCP) {
    this->at = modem;
    this->mux = TINY_GSM_INVALID_MUX;
    this->protocol = protocol;
    this->sock_available = 0;
    this->prev_check = 0;
    this->sock_connected = false;
    this->got_data = false;

    rx.clear();

    return true;
  }

public:
  virtual int connect(const char *host, uint16_t port, int timeout_s) {
    stop();
    delay(1000); // wait a second between disconnect and connect
    TINY_GSM_YIELD();
    rx.clear();

    sock_connected = at->modemConnect(host, port, &mux, false, timeout_s, protocol, this);
    if (!sock_connected) stop();

    return sock_connected;
  }

  virtual int connect(IPAddress ip, uint16_t port, int timeout_s) {
    String host; host.reserve(16);
    host += ip[0];
    host += ".";
    host += ip[1];
    host += ".";
    host += ip[2];
    host += ".";
    host += ip[3];
    return connect(host.c_str(), port, timeout_s);
  }
  virtual int connect(const char *host, uint16_t port) {
    return connect(host, port, 75);
  }
  virtual int connect(IPAddress ip, uint16_t port) {
    return connect(ip, port, 75);
  }

  virtual void stop() {
    if (at && mux < TINY_GSM_MUX_COUNT && at->sockets[mux] == this) {
      uint8_t owned = mux;
      at->modemDisconnect(owned);
      if (at->sockets[owned] == this) at->sockets[owned] = NULL;
    }
    mux = TINY_GSM_INVALID_MUX;
    sock_connected = false;
    sock_available = 0;
    got_data = false;
    rx.clear();
  }

  virtual size_t write(const uint8_t *buf, size_t size) {
    if (!at || mux >= TINY_GSM_MUX_COUNT || at->sockets[mux] != this) return 0;
    TINY_GSM_YIELD();
    at->maintain();
    return at->modemSend(buf, size, mux);
  }
  
  virtual size_t write(uint8_t c) {
    return write(&c, 1);
  }
  
  virtual size_t write(const char *str) {
    if (str == NULL) return 0;
    return write((const uint8_t *)str, strlen(str));
  }

  virtual int available() {
    if (!at || mux >= TINY_GSM_MUX_COUNT || at->sockets[mux] != this) return 0;
    DBG("> available");
    TINY_GSM_YIELD();
    if (!rx.size()) {
      /* Workaround: sometimes module forgets to notify about data arrival.
      TODO: Currently we ping the module periodically,
      but maybe there's a better indicator that we need to poll */
      if (millis() - prev_check > 1000) {
        got_data = true;
        prev_check = millis();
        DBG("force check");
      }
      at->maintain();
    }
    DBG("< available mux=", mux, "fifo=", rx.size(), "modem=", sock_available);
    return rx.size() + sock_available;
  }

  virtual int read(uint8_t *buf, size_t size) {
    if (!at || mux >= TINY_GSM_MUX_COUNT || at->sockets[mux] != this) return -1;
    TINY_GSM_YIELD();
    at->maintain();
    size_t cnt = 0;
    while (cnt < size) {
      size_t chunk = TinyGsmMin(size-cnt, rx.size());
      if (chunk > 0) {
        rx.get(buf, chunk);
        buf += chunk;
        cnt += chunk;
        continue;
      }
      /* Workaround: sometimes module forgets to notify about data arrival.
      TODO: Currently we ping the module periodically,
      but maybe there's a better indicator that we need to poll */
      if (millis() - prev_check > 5000) {
        got_data = true;
        prev_check = millis();
      }
      /* TODO: Read directly into user buffer? */
      at->maintain();
      if (sock_available > 0) {
        int n = at->modemRead(TinyGsmMin((uint16_t)rx.free(), sock_available), mux);
        if (n == 0) break;
      } else {
        break;
      }
    }
    if(cnt == 0) return -1;
    return cnt;
  }
  virtual int read() {
    uint8_t c;
    if (read(&c, 1) == 1) {
      return c;
    }
    return -1;
  }

  virtual int peek() { return -1; } /* TODO */
  
  virtual void flush() { at->stream.flush(); }
  
  virtual uint8_t connected() {
    if (available()) {
      return true;
    }
    DBG("< connected()", sock_connected);
    return sock_connected;
  }
  virtual operator bool() { return connected(); }

  /*
   * Extended API
   */

  String remoteIP()  __attribute__((error("Not implemented")));

protected:
  TinyGsmSaraG450*   at;
  uint8_t         mux;
  SocketProtocol  protocol;
  uint16_t        sock_available;
  uint32_t        prev_check;
  bool            sock_connected;
  bool            got_data;
  RxFifo          rx;
};


class GsmClientSecure : public GsmClient
{
public:
  GsmClientSecure() {}

  GsmClientSecure(TinyGsmSaraG450& modem, uint8_t mux = 1, SocketProtocol protocol = TCP)
    : GsmClient(modem, mux, protocol)
  {}

public:
  virtual int connect(const char *host, uint16_t port, int timeout_s) {
    stop();
    TINY_GSM_YIELD();
    rx.clear();
    sock_connected = at->modemConnect(host, port, &mux, true, timeout_s, protocol, this);
    if (!sock_connected) stop();
    return sock_connected;
  }
};


public:

  TinyGsmSaraG450(Stream& stream)
    : stream(stream)
  {
    memset(sockets, 0, sizeof(sockets));
  }

  /*
   * Basic functions
   */

  // bool begin(const char* pin = NULL) {
  //   return init(pin);
  // }

  bool init() {
    DBG(GF("### TinyGSM Version:"), TINYGSM_VERSION);

    powerOnIo();

    if (!testAT()) {
      return false;
    }

    // When we send multiple ATs, we get multiple OKs back, but delayed. 
    // Make sure we catch them all and clear the buffers. Otherwise a 
    // rogue OK will mess things up later.
    delay(1000);
    clearRxStreamBuffer();

    sendAT(GF("E0"));   // Echo Off
    if (waitResponse() != 1) {
      return false;
    }
    // sendAT(GF("&W"));   // Echo Off sometimes only takes affect after we force a save
    // if (waitResponse(30000) != 1) { // Takes long to save. Normally <1s, but it could be more.
    //   return false;
    // }
    // Echo off takes a while to be affective
    // delay(200);
    clearRxStreamBuffer();

#ifdef TINY_GSM_DEBUG
    sendAT(GF("+CMEE=2"));  // turn on verbose error codes
#else
    sendAT(GF("+CMEE=0"));  // turn off error codes
#endif
    if(waitResponse() != 1) {
      return false;
    }

    if(!getModemName()) { // getModemName() returns a string. Shouldn't we check for empty string?
      return false;
    }

    return true;
  }

  bool initSim(const char* pin = NULL) {
    int ret = getSimStatus(1000);
    // if the sim isn't ready and a pin has been provided, try to unlock the sim
    if (ret != SIM_READY && pin != NULL && strlen(pin) > 0) {
      simUnlock(pin);
      return (getSimStatus() == SIM_READY);
    }
    // if the sim is ready, or it's locked but no pin has been provided, return true
    else {
      clearRxStreamBuffer();
      return (ret == SIM_READY);
    }
  }

  String getModemName() {
    sendAT(GF("+CGMI"));
    String res1;
    if (waitResponse(1000L, res1) != 1) {
      return "u-blox Cellular Modem"; // TODO: shouldn't we return false?
    }
    res1.replace(GSM_NL "OK" GSM_NL, "");
    res1.trim();

    sendAT(GF("+GMM"));
    String res2;
    if (waitResponse(1000L, res2) != 1) {
      return "u-blox Cellular Modem"; // TODO: shouldn't we return false?
    }
    res2.replace(GSM_NL "OK" GSM_NL, "");
    res2.trim();

    String name = res1 + String(' ') + res2;
    DBG("### Modem:", name);
    if (name.startsWith("u-blox SARA-R4") || name.startsWith("u-blox SARA-N4")) {
      DBG("### WARNING:  You are using the wrong TinyGSM modem!");
    }
    else if (name.startsWith("u-blox SARA-N2")) {
      DBG("### SARA N2 NB-IoT modems not supported!");
    }

    return name;
  }

  void setBaud(unsigned long baud) {
    sendAT(GF("+IPR="), baud);
  }

  bool testAT(unsigned long timeout_ms = 10000L) {
    for (unsigned long start = millis(); millis() - start < timeout_ms; ) {
      sendAT(GF(""));
      if (waitResponse(1000) == 1) { // first response to AT takes a while. +-1 second.
        return true;
      }
      delay(200);
    }
    return false;
  }

  // Host-only teardown: safe even when the modem cannot answer AT commands.
  void invalidateSockets() {
    for (unsigned i = 0; i < TINY_GSM_MUX_COUNT; ++i) {
      GsmClient* sock = sockets[i];
      if (sock) {
        sock->mux = TINY_GSM_INVALID_MUX;
        sock->sock_connected = false;
        sock->sock_available = 0;
        sock->got_data = false;
        sock->rx.clear();
      }
      sockets[i] = NULL;
    }
  }

  bool needsRecovery() const { return unsynchronized; }
  void invalidateChannel() { unsynchronized = true; invalidateSockets(); }
  // Only call after a physical reset/power cycle, never to retry a timed-out command.
  void resetChannel() { invalidateSockets(); unsynchronized = false; commandPending = false; }

  void maintain() {
    if (unsynchronized) return;
    clearRxStreamBuffer(); // helps to process URCs
    for (int mux = 0; mux < TINY_GSM_MUX_COUNT; mux++) {
      GsmClient* sock = sockets[mux];
      if (sock && sock->got_data) {
        sock->got_data = false;
        size_t available = modemGetAvailable(mux);
        sock->sock_available = available;
      }
    }
  }

  void clearRxStreamBuffer() {
    uint32_t start = millis();
    while (stream.available() && millis() - start < 100) {
      waitResponse(15, NULL, NULL);
    }
  }

  bool factoryDefault() {
    sendAT(GF("+UFACTORY=0,1"));  // No factory restore, erase NVM
    waitResponse();
    sendAT(GF("+CFUN=16"));   // Reset
    return waitResponse() == 1;
  }

  String getModemInfo() {
    delay(100);
    clearRxStreamBuffer();
    sendAT(GF("I"));
    String res;
    if (waitResponse(1000L, res) != 1) {
      return "";
    }
    res.replace(GSM_NL "OK" GSM_NL, "");
    res.replace(GSM_NL, " ");
    res.trim();
    return res;
  }

  bool hasSSL() {
    return true;
  }

  bool hasWifi() {
    return false;
  }

  bool hasGPRS() {
    return true;
  }

  /*
   * Power functions
   */

  bool softRestart() {
    if (!testAT()) {
      return false;
    }
    sendAT(GF("+CFUN=16"));
    if (waitResponse(180000L) != 1) {
      return false;
    }
    return true;
  }

  void hardRestart() {
    powerOffIo();
    delay(3000);
    powerOnIo();
  }

  bool poweroff() {
    sendAT(GF("+CPWROFF"));
    return waitResponse(40000L) == 1;
  }

  void powerOffIo() {
    #if defined(TINY_GSM_PIN_POWER_OFF)
      pinMode(TINY_GSM_PIN_POWER_OFF, OUTPUT);
      digitalWrite(TINY_GSM_PIN_POWER_OFF, LOW);
      delay(1000);
      digitalWrite(TINY_GSM_PIN_POWER_OFF, HIGH);
      pinMode(TINY_GSM_PIN_POWER_OFF, INPUT);
      delay(1000);
    #else
      #error "Please define TINY_GSM_PIN_POWER_OFF"
    #endif
  }

  void powerOnIo() {
    #if defined(TINY_GSM_PIN_POWER_ON)
      pinMode(TINY_GSM_PIN_POWER_ON, OUTPUT);
      digitalWrite(TINY_GSM_PIN_POWER_ON, LOW);
      delay(1000);
      digitalWrite(TINY_GSM_PIN_POWER_ON, HIGH);
      pinMode(TINY_GSM_PIN_POWER_ON, INPUT);
      delay(1000);
    #else
      #error "Please define TINY_GSM_PIN_POWER_ON"
    #endif
  }

  bool radioOff() {
    sendAT(GF("+CFUN=0"));
    if (waitResponse(180000L) != 1) {
      return false;
    }
    delay(3000);
    return true;
  }

  bool sleepEnable(bool enable = true)  __attribute__((error("Not implemented")));

  /*
   * SIM card functions
   */

  bool simUnlock(const char *pin) {
    clearRxStreamBuffer();
    sendAT(GF("+CPIN=\""), pin, GF("\""));
    return waitResponse() == 1;
  }

  String getSimCCID() {
    clearRxStreamBuffer();
    sendAT(GF("+CCID"));
    if (waitResponse(GF(GSM_NL "+CCID:")) != 1) {
      return "";
    }
    String res = readTextUntil('\n');
    waitResponse();
    res.trim();
    return res;
  }

  String getIMEI() {
    clearRxStreamBuffer();
    sendAT(GF("+CGSN"));
    // if (waitResponse(GF(GSM_NL)) != 1) {
    //   return "";
    // }
    String res = "";
    for(int i = 0; res == "" && i<3; i++) {
      res = readTextUntil('\n');
      res.trim();
      if(res == "AT+CGSN") {
        res = "";
      }
    }
    waitResponse();
    // res.trim();
    return res;
  }

  SimStatus getSimStatus(unsigned long timeout_ms = 10000L) {
    for (unsigned long start = millis(); millis() - start < timeout_ms; ) {
      clearRxStreamBuffer();
      sendAT(GF("+CPIN?"));
      // Waiting for sim to unlock response can be slow - saw 5 seconds
      if (waitResponse(6000, GF(GSM_NL "+CPIN:")) != 1) {
        delay(1000);
        continue;
      }
      int status = waitResponse(GF("READY"), GF("SIM PIN"), GF("SIM PUK"), GF("NOT INSERTED"));
      waitResponse();
      switch (status) {
        case 2:
        case 3:  return SIM_LOCKED;
        case 1:  return SIM_READY;
        default: return SIM_ERROR;
      }
    }
    return SIM_ERROR;
  }

  RegStatus getGsmRegistrationStatus() {
    clearRxStreamBuffer();
    sendAT(GF("+CREG?"));
    /* Saw that creg can take 3 seconds to return
13:45:02.030 -> AT+CREG?
13:45:03.025 -> [13483] ### waitResponse timeout
13:45:04.022 -> AT+CREG?
13:45:04.055 -> 
13:45:04.055 -> +CREG: 0,0
13:45:04.055 -> 
13:45:04.055 -> OK
and later we get the second response confusing things
    */
    if (waitResponse(5000, GF(GSM_NL "+CREG:")) != 1) {
      return REG_UNKNOWN;
    }
    streamSkipUntil(','); /* Skip format (0) */
    int status = readTextUntil('\n').toInt();
    waitResponse();
    return (RegStatus)status;
  }

  RegStatus getGprsRegistrationStatus() {
    clearRxStreamBuffer();
    sendAT(GF("+CGREG?"));
    if (waitResponse(GF(GSM_NL "+CGREG:")) != 1) {
      return REG_UNKNOWN;
    }
    streamSkipUntil(','); /* Skip format (0) */
    int status = readTextUntil('\n').toInt();
    waitResponse();
    return (RegStatus)status;
  }

  String getOperator() {
    clearRxStreamBuffer();
    sendAT(GF("+COPS?"));
    if (waitResponse(GF(GSM_NL "+COPS:")) != 1) {
      return "";
    }
    streamSkipUntil('"'); /* Skip mode and format */
    String res = readTextUntil('"');
    waitResponse();
    return res;
  }

  /*
   * Generic network functions
   */

  // Get signal strenght. Saw this command taking 11 seconds to return.
  int16_t getSignalQuality() {
    clearRxStreamBuffer();
    sendAT(GF("+CSQ"));
    if (waitResponse(30000, GF(GSM_NL "+CSQ:")) != 1) {
      return 99;
    }
    int res = readTextUntil(',').toInt();
    waitResponse();
    clearRxStreamBuffer();
    return res;
  }

  bool isNetworkGsmConnected() {
    RegStatus s = getGsmRegistrationStatus();
    if (s == REG_OK_HOME || s == REG_OK_ROAMING)
      return true;
    else return false;
  }

  bool isNetworkGprsConnected() {
    RegStatus s = getGprsRegistrationStatus();
    if (s == REG_OK_HOME || s == REG_OK_ROAMING)
      return true;
    else return false;
  }

  // Seen this take 30s, so could be more. Or should we delay shorter for cases where there is no reception?
  bool waitForNetworkGsm(unsigned long timeout_ms = 60000L) {
    for (unsigned long start = millis(); millis() - start < timeout_ms; ) {
      if (isNetworkGsmConnected()) {
        return true;
      }
      delay(1000);
    }
    return false;
  }

  bool waitForNetworkGprs(unsigned long timeout_ms = 60000L) {
    for (unsigned long start = millis(); millis() - start < timeout_ms; ) {
      if (isNetworkGprsConnected()) {
        return true;
      }
      delay(1000);
    }
    return false;
  }

  /*
   * GPRS functions
   */

  bool gprsAttach() {
    clearRxStreamBuffer();
    sendAT(GF("+CGATT=1"));  // attach to GPRS
    if (waitResponse(360000, GF(GSM_NL "+CGATT:")) != 1) {
      return false;
    }
    int status = readTextUntil('\n').toInt();
    waitResponse();
    if(status==1) return true;
    else return false;
  }


  RegStatus getGprsAttachedStatus() {
    clearRxStreamBuffer();
    sendAT(GF("+CGATT?"));
    if (waitResponse(GF(GSM_NL "+CGATT:")) != 1) {
      return REG_UNKNOWN;
    }
    //streamSkipUntil(','); /* Skip format (0) */
    int status = readTextUntil('\n').toInt();
    waitResponse();
    return (RegStatus)status;
  }

  bool isGprsAttached() {
    RegStatus s = getGprsRegistrationStatus();
    if (s == 1) {
      return true;
    }
    else return false;
  }

  bool waitForGprsAttached(unsigned long timeout_ms = 60000L) {
    for (unsigned long start = millis(); millis() - start < timeout_ms; ) {
      if (isGprsAttached()) {
        return true;
      }
      delay(1000);
    }
    return false;
  }

  bool gprsConnect(const char* apn, const char* user = NULL, const char* pwd = NULL) {
    DBG("> gprsConnect()");

    if (!gprsDisconnect()) return false;
    sendAT(GF("+UPSD=0,1,\""), apn, '"');
    if (waitResponse() != 1) return false;
    sendAT(GF("+UPSD=0,2,\""), user ? user : "", '"');
    if (waitResponse() != 1) return false;
    sendAT(GF("+UPSD=0,3,\""), pwd ? pwd : "", '"');
    if (waitResponse() != 1) return false;
    sendAT(GF("+UPSD=0,7,\"0.0.0.0\""));
    if (waitResponse() != 1) return false;
    pdpActivationResult = -1;
    sendAT(GF("+UPSDA=0,3"));
    if (waitResponse(180000UL) != 1) return false;
    // G450 acknowledges first, then reports completion asynchronously with +UUPSDA.
    uint32_t start = millis();
    while (pdpActivationResult < 0 && !needsRecovery() && millis() - start < 180000UL)
      waitResponse(100, NULL, NULL);
    if (pdpActivationResult < 0) { invalidateChannel(); return false; }
    if (pdpActivationResult != 0) return false;
    return isGprsConnected();
  }

  bool gprsDisconnect() {
    sendAT(GF("+UPSND=0,8"));
    if (waitResponse(GF("+UPSND: 0,8,")) != 1) return false;
    int active = readTextUntil('\n').toInt();
    if (waitResponse() != 1) return false;
    if (active == 0) return true;
    if (active != 1) return false;
    invalidateSockets();
    sendAT(GF("+UPSDA=0,4"));
    if (waitResponse(40000UL) != 1) return false;
    sendAT(GF("+UPSND=0,8"));
    if (waitResponse(GF("+UPSND: 0,8,")) != 1) return false;
    active = readTextUntil('\n').toInt();
    return waitResponse() == 1 && active == 0;
  }

  bool isGprsConnected() {
    sendAT(GF("+CGATT?"));
    if (waitResponse(GF(GSM_NL "+CGATT:")) != 1) {
      return false;
    }
    int res = readTextUntil('\n').toInt();
    if (waitResponse() != 1) return false;
    if (res != 1)
      return false;
 
    return localIP() != IPAddress(0,0,0,0);
  }

  /*
   * IP Address functions
   */

  String getLocalIP() {
    sendAT(GF("+UPSND=0,0"));
    if (waitResponse(GF(GSM_NL "+UPSND:")) != 1) {
      return "";
    }
    streamSkipUntil(',');  // Skip PSD profile
    streamSkipUntil('\"'); // Skip request type
    String res = readTextUntil('\"');
    if (waitResponse() != 1) {
      return "";
    }
    return res;
  }

  IPAddress localIP() {
    return TinyGsmIpFromString(getLocalIP());
  }

  /*
   * Phone Call functions
   */

  bool setGsmBusy(bool busy = true) __attribute__((error("Not implemented")));

  bool callAnswer()  __attribute__((error("Not implemented")));

  bool callNumber(const String& number)  __attribute__((error("Not implemented")));

  bool callHangup()  __attribute__((error("Not implemented")));

  /*
   * Messaging functions
   */

  String sendUSSD(const String& code)  __attribute__((error("Not implemented")));

  bool sendSMS(const String& number, const String& text) {
    sendAT(GF("+CSCS=\"GSM\""));  // Set GSM default alphabet
    waitResponse();
    sendAT(GF("+CMGF=1"));  // Set preferred message format to text mode
    waitResponse();
    sendAT(GF("+CMGS=\""), number, GF("\""));  // set the phone number
    if (waitResponse(GF(">")) != 1) {
      return false;
    }
    stream.print(text);  // Actually send the message
    stream.write((char)0x1A);
    stream.flush();
    return waitResponse(60000L) == 1;
  }

  bool sendSMS_UTF16(const String& number, const void* text, size_t len)  __attribute__((error("Not implemented")));


  /*
   * Location functions
   */

  String getGsmLocation() {
    sendAT(GF("+ULOC=2,3,0,120,1"));
    if (waitResponse(30000L, GF(GSM_NL "+UULOC:")) != 1) {
      return "";
    }
    String res = readTextUntil('\n');
    waitResponse();
    res.trim();
    return res;
  }

  /*
   * Battery & temperature functions
   */

  uint16_t getBattVoltage() __attribute__((error("Not implemented")));

  int8_t getBattPercent() {
    sendAT(GF("+CIND?"));
    if (waitResponse(GF(GSM_NL "+CIND:")) != 1) {
      return 0;
    }

    int res = readTextUntil(',').toInt();
    int8_t percent = res*20;  // return is 0-5
    // Wait for final OK
    waitResponse();
    return percent;
  }

  uint8_t getBattChargeState() __attribute__((error("Not implemented")));

  bool getBattStats(uint8_t &chargeState, int8_t &percent, uint16_t &milliVolts) {
    percent = getBattPercent();
    return true;
  }

  // This would only available for a small number of modules in this group (TOBY-L)
  float getTemperature()  __attribute__((error("Not implemented")));

  /*
   * Client related functions
   */

protected:

  bool modemConnect(const char* host, uint16_t port, uint8_t* mux,
                    bool ssl = false, int timeout_s = 120, SocketProtocol protocol = TCP, GsmClient* owner = NULL)
  {
    DBG("> modemConnect");
    uint32_t timeout_ms = ((uint32_t)timeout_s)*1000;

    sendAT(GF("+USOCR="), protocol);  // create a socket
    if (waitResponse(GF(GSM_NL "+USOCR:")) != 1) {  // reply is +USOCR: ## of socket created
      DBG("< modemConnect socket create error");
      return false;
    }
    String allocated = readTextUntil('\n');
    allocated.trim();
    if (allocated.length() != 1 || allocated[0] < '0' || allocated[0] >= '0' + TINY_GSM_MUX_COUNT) {
      invalidateChannel();
      return false;
    }
    uint8_t id = allocated[0] - '0';
    if (waitResponse() != 1 || !owner || sockets[id]) {
      invalidateChannel();
      return false;
    }
    *mux = id;
    sockets[id] = owner;

    if (ssl) {
      sendAT(GF("+USOSEC="), *mux, ",1");
      if (waitResponse() != 1) return false;
    }

    // Enable NODELAY
    if (protocol == TCP) {
      sendAT(GF("+USOSO="), *mux, GF(",6,1,1"));
      if (waitResponse() != 1) return false;
    }

    // Enable KEEPALIVE, 30 sec
    //sendAT(GF("+USOSO="), *mux, GF(",6,2,30000"));
    //waitResponse();

    // connect on the allocated socket
    /*
    11:39:41.282 -> AT+USOCO=0,"h0.io",46
    11:39:42.743 -> 
    11:39:42.743 -> OK
    11:39:43.705 -> 
    11:39:43.705 -> OK
    */
    sendAT(GF("+USOCO="), *mux, ",\"", host, "\",", port);
    int rsp = waitResponse(timeout_ms);
    if (rsp != 1) return false;

    /*
      After a connect we can't immediately write data or else we get:
      -> AT+USOWR=0,3
      -> CME ERROR: Operation not allowed
      Wait for socket read command to return a valid before continuing
    */
    uint32_t startMillis = millis();
    while(millis() - startMillis < 30000) { // sockets[*mux]->_timeout wasn't long enough for AWS S3
      sendAT(GF("+USORD="), *mux, ",0");
      rsp = waitResponse(GF(GSM_NL "+USORD:"));
      if (rsp == 1) {
        int replyMux, count;
        if (!readNumber(',', 6, replyMux) || !readAvailableLength(count)) return false;
        if (replyMux != *mux) { invalidateChannel(); return false; }
        if (waitResponse() != 1) return false;

        // Connected and can read
        DBG("< modemConnect");
        return true;
      } else {
        DBG("Read result is ERROR");
      }
      if (needsRecovery()) return false;
      delay(200);
      yield();
    }

    DBG("< modemConnect: can't read timeout");
    return false;
  }

  bool modemDisconnect(uint8_t mux) {
    if (mux >= TINY_GSM_MUX_COUNT || unsynchronized) return false;
    sendAT(GF("+USOCL="), mux);
    int response = waitResponse(1000);
    if (sockets[mux]) sockets[mux]->sock_connected = false;
    if (response == 1) return true;
    if (needsRecovery()) return false;
    // A remote close may already have freed the ID. Confirm before losing ownership.
    sendAT(GF("+USOCTL="), mux, ",0");
    response = waitResponse();
    if (response == 2 || response == 3) return true;
    invalidateChannel();
    return false;
  }

  int16_t modemSend(const void* buff, size_t len, uint8_t mux) {
    if (mux >= TINY_GSM_MUX_COUNT || !sockets[mux] || unsynchronized || len > 1024) return 0;
    DBG("> modemSend");
    sendAT(GF("+USOWR="), mux, ',', len);
    if (waitResponse(GF("@")) != 1) {
      DBG("< modemSend: Result not @");
      return 0;
    }
    // 50ms delay, see AT manual section 25.10.4
    delay(50);
    if (stream.write((const uint8_t*)buff, len) != len) { invalidateChannel(); return 0; }
    stream.flush();
    if (waitResponse(GF(GSM_NL "+USOWR:")) != 1) {
      DBG("< modemSend: Result not +USOWR:");
      return 0;
    }
    int replyMux, sent;
    if (!readNumber(',', 6, replyMux) || !readNumber('\n', len, sent)) return 0;
    if (waitResponse() != 1 || replyMux != mux || sent < 0 || (size_t)sent > len) {
      invalidateChannel();
      return 0;
    }
    DBG("< modemSend");
    return sent;
  }

  size_t modemRead(size_t size, uint8_t mux) {
    if (mux >= TINY_GSM_MUX_COUNT || !sockets[mux] || unsynchronized) return 0;
    GsmClient* sock = sockets[mux];
    size = TinyGsmMin(size, (size_t)sock->rx.free());
    sendAT(GF("+USORD="), mux, ',', size);
    if (waitResponse(GF(GSM_NL "+USORD:")) != 1) return 0;
    int replyMux, len;
    if (!readNumber(',', 6, replyMux) || !readNumber(',', size, len)) return 0;
    if (replyMux != mux || len < 0 || (size_t)len > size || !expectByte('"')) {
      invalidateChannel();
      return 0;
    }
    uint32_t start = millis();
    for (int i = 0; i < len; ++i) {
      while (!stream.available() && millis() - start < sock->_timeout) TINY_GSM_YIELD();
      int c = stream.read();
      if (c < 0 || millis() - start >= sock->_timeout) { invalidateChannel(); return 0; }
      sock->rx.put((uint8_t)c);
    }
    if (!expectByte('"') || waitResponse() != 1) { invalidateChannel(); return 0; }
    sock->sock_available = sock->sock_available > len ? sock->sock_available - len : 0;
    return len;
  }

  size_t modemGetAvailable(uint8_t mux) {
    if (mux >= TINY_GSM_MUX_COUNT || !sockets[mux] || unsynchronized) return 0;
    DBG("> modemAvailable");
    // Delay 20ms before sending command, but check for URC's
    // waitResponse(20);

    sendAT(GF("+USORD="), mux, ",0");
    size_t result = 0;
    uint8_t res = waitResponse(GF(GSM_NL "+USORD:"));
    if (res == 1) {
      int replyMux, count;
      if (!readNumber(',', 6, replyMux) || !readAvailableLength(count)) return 0;
      if (replyMux != mux) { invalidateChannel(); return 0; }
      if (waitResponse() != 1) return 0;
      result = count;
    } else if(res == 2) {
      // ERROR means socket is disconnected.
      // modemDisconnect(mux);
      if (sockets[mux]) sockets[mux]->sock_connected = false; // May already be invalidated by a PDP URC.
      DBG("< modemAvailable: modemGetAvailable ERROR");
      return 0;
    } else {
      // Unknown response.
      DBG("< modemAvailable: modemGetAvailable error (not +USORD:)");
      return 0;
    }

    // If there is 0 bytes to read, check if the socket is still connected.
    if (!sockets[mux] || unsynchronized) return 0;
    GsmClient* sock = sockets[mux];
    if (!result && sock->sock_connected) {
      bool connected = modemGetConnected(mux);
      if (sockets[mux] == sock) sock->sock_connected = connected;
    }

    DBG("< modemAvailable", result);
    return result;
  }

  bool modemGetConnected(uint8_t mux) {
    // TODO: Only do this for TCP sockets, as +USOCTL=mux,10 only works for TCP
    if (mux >= TINY_GSM_MUX_COUNT || !sockets[mux] || unsynchronized) return false;
    DBG("> modemGetConnected");

    if(sockets[mux]->protocol == TCP) {
      // NOTE:  Querying a closed socket gives an error "operation not allowed"
      sendAT(GF("+USOCTL="), mux, ",10");
      uint8_t res = waitResponse(GF(GSM_NL "+USOCTL:"));
      if(res == 1) {
        // Valid response, need to read state
      }
      else if (res == 2) {
        // ERROR - means socket is not connected
        readTextUntil('\n'); // read the rest of the error string to purge the buffer
        DBG("< modemGetConnected: ERROR - socket not connected");
        return false;
      }
      else if (res == 3) {
        // +CME ERROR: Operation not allowed - means socket is not connected
        readTextUntil('\n'); // read the rest of the error string to purge the buffer
        DBG("< modemGetConnected: +CME ERROR: - socket not connected");
        return false;
      }
      else {
        // Unknown response
        DBG("< modemGetConnected: Socket connection state error");
        return false;
      }

      streamSkipUntil(','); // Skip mux
      streamSkipUntil(','); // Skip type
      int result = readTextUntil('\n').toInt();
      // 0: the socket is in INACTIVE status (it corresponds to CLOSED status
      // defined in RFC793 "TCP Protocol Specification" [112])
      // 1: the socket is in LISTEN status
      // 2: the socket is in SYN_SENT status
      // 3: the socket is in SYN_RCVD status
      // 4: the socket is in ESTABILISHED status
      // 5: the socket is in FIN_WAIT_1 status
      // 6: the socket is in FIN_WAIT_2 status
      // 7: the sokcet is in CLOSE_WAIT status
      // 8: the socket is in CLOSING status
      // 9: the socket is in LAST_ACK status
      // 10: the socket is in TIME_WAIT status
      waitResponse();
      DBG("< modemGetConnected");
      return (result != 0);

    } else {
      // UDP
      DBG("< modemGetConnected");
      return sockets[mux]->sock_connected;
    }
  }

public:

  /*
   Utilities
   */

  template<typename T>
  void streamWrite(T last) {
    stream.print(last);
    delay(sizeof(last)); // delay 1ms per char sent out to be safe
  }
 
  template<typename T, typename... Args>
  void streamWrite(T head, Args... tail) {
    stream.print(head);
    delay(sizeof(head)); // delay 1ms per char sent out to be safe
    streamWrite(tail...);
  }
 
  template<typename... Args>
  void sendAT(Args... cmd) {
    if (unsynchronized) return;
    commandPending = true;
    streamWrite("AT", cmd..., GSM_NL);
    stream.flush(); // flush does not seem to work on SAMD boards
    TINY_GSM_YIELD();
    /* DBG("### AT:", cmd...); */
  }
 
  String readTextUntil(char delimiter) {
    String result;
    uint32_t start = millis();
    while (millis() - start < 1000 && result.length() < 1024) {
      int c = stream.read();
      if (c < 0) { TINY_GSM_YIELD(); continue; }
      if (c == delimiter) return result;
      result += (char)c;
    }
    invalidateChannel();
    return "";
  }

  bool expectByte(char expected) {
    uint32_t start = millis();
    while (!stream.available() && millis() - start < 1000) TINY_GSM_YIELD();
    if (stream.read() == expected) return true;
    invalidateChannel();
    return false;
  }

  bool readAvailableLength(int& value) {
    String field = readTextUntil('\n');
    field.trim();
    char* end;
    long parsed = strtol(field.c_str(), &end, 10);
    // G450 also returns the read-form zero-byte data field: +USORD: id,count,"".
    if (end == field.c_str() || parsed < 0 || parsed > 65535 ||
        (*end && strcmp(end, ",\"\"") != 0)) {
      invalidateChannel();
      return false;
    }
    value = parsed;
    return true;
  }

  bool readNumber(char delimiter, int maximum, int& value) {
    uint32_t start = millis();
    value = 0;
    bool digit = false, trailing = false;
    unsigned count = 0;
    while (millis() - start < 1000 && count < 16) {
      int c = stream.read();
      if (c < 0) { TINY_GSM_YIELD(); continue; }
      ++count;
      if (c == delimiter && digit) return true;
      if (c == ' ' || c == '\r') { if (digit) trailing = true; continue; }
      if (c < '0' || c > '9' || trailing) break;
      digit = true;
      value = value * 10 + c - '0';
      if (value > maximum) break;
    }
    invalidateChannel();
    return false;
  }

  bool streamSkipUntil(const char c, const unsigned long timeout_ms = 1000L) {
    unsigned long startMillis = millis();
    while (millis() - startMillis < timeout_ms) {
      while (millis() - startMillis < timeout_ms && !stream.available()) {
        TINY_GSM_YIELD();
      }
      if (stream.read() == c) {
        return true;
      }
    }
    return false;
  }

  // TODO: Optimize this!
  uint8_t waitResponse(uint32_t timeout_ms, String& data,
                       GsmConstStr r1=GFP(GSM_OK), GsmConstStr r2=GFP(GSM_ERROR),
                       GsmConstStr r3=GFP(GSM_CME_ERROR), GsmConstStr r4=NULL, GsmConstStr r5=NULL)
  {
    /*String r1s(r1); r1s.trim();
    String r2s(r2); r2s.trim();
    String r3s(r3); r3s.trim();
    String r4s(r4); r4s.trim();
    String r5s(r5); r5s.trim();
    DBG("### ..:", r1s, ",", r2s, ",", r3s, ",", r4s, ",", r5s);*/
    if (unsynchronized) return 0;
    data.reserve(64);
    int index = 0;
    unsigned long startMillis = millis();
    do {
      yield();
      TINY_GSM_YIELD();
      while (stream.available() > 0 && millis() - startMillis < timeout_ms) {
        yield();
        TINY_GSM_YIELD();
        int a = stream.read();
        if (a <= 0) continue; // Skip 0x00 bytes, just in case
        if (data.length() >= 1024) { invalidateChannel(); goto finish; }
        data += (char)a;
        if (r1 && data.endsWith(r1)) {
          index = 1;
          goto finish;
        } else if (r2 && data.endsWith(r2)) {
          index = 2;
          goto finish;
        } else if (r3 && data.endsWith(r3)) {
          index = 3;
          if (r3 == GFP(GSM_CME_ERROR)) {
            streamSkipUntil('\n');  // Read out the error
          }
          goto finish;
        } else if (r4 && data.endsWith(r4)) {
          index = 4;
          goto finish;
        } else if (r5 && data.endsWith(r5)) {
          index = 5;
          goto finish;
        } else if (data.endsWith(GF("+UUSORD:"))) {
          int mux, len;
          if (!readNumber(',', 6, mux) || !readNumber('\n', 65535, len)) goto finish;
          if (mux >= 0 && mux < TINY_GSM_MUX_COUNT && sockets[mux]) {
            sockets[mux]->got_data = true;
            sockets[mux]->sock_available = len;
          }
          data = "";
          DBG("### URC Data Received:", len, "on", mux);
        } else if (data.endsWith(GF("+UUPSDA:"))) {
          String result = readTextUntil('\n');
          char* end;
          long value = strtol(result.c_str(), &end, 10);
          if (end == result.c_str() || value < 0 || value > 65535 ||
              (*end && *end != ',' && *end != '\r')) {
            invalidateChannel();
            goto finish;
          }
          pdpActivationResult = value;
          data = "";
        } else if (data.endsWith(GF("+UUPSDD:"))) {
          streamSkipUntil('\n');
          invalidateSockets();
          data = "";
        } else if (data.endsWith(GF("+UUSOCL:"))) {
          int mux;
          if (!readNumber('\n', 6, mux)) goto finish;
          if (mux >= 0 && mux < TINY_GSM_MUX_COUNT && sockets[mux]) {
            sockets[mux]->sock_connected = false;
          }
          data = "";
          DBG("### URC Sock Closed: ", mux);
        }
      }
    } while (millis() - startMillis < timeout_ms);
finish:
    if (index && (data.endsWith(GFP(GSM_OK)) || data.endsWith(GFP(GSM_ERROR)) || index == 3)) commandPending = false;
    if (!index && commandPending) invalidateChannel();
    if (!index) {
      data.trim();
      if (data.length()) {
        DBG("### Unhandled:", data);
      } else {
        DBG("### waitResponse timeout");
      }
      data = "";
    }
    //data.replace(GSM_NL, "/");
    //DBG('<', index, '>', data);
    // DBG("WaitResponse() took: ", (millis() - startMillis), "ms");
    return index;
  }

  uint8_t waitResponse(uint32_t timeout_ms,
                       GsmConstStr r1=GFP(GSM_OK), GsmConstStr r2=GFP(GSM_ERROR),
                       GsmConstStr r3=GFP(GSM_CME_ERROR), GsmConstStr r4=NULL, GsmConstStr r5=NULL)
  {
    String data;
    return waitResponse(timeout_ms, data, r1, r2, r3, r4, r5);
  }

  uint8_t waitResponse(GsmConstStr r1=GFP(GSM_OK), GsmConstStr r2=GFP(GSM_ERROR),
                       GsmConstStr r3=GFP(GSM_CME_ERROR), GsmConstStr r4=NULL, GsmConstStr r5=NULL)
  {
    return waitResponse(1000, r1, r2, r3, r4, r5);
  }

public:
  Stream&       stream;

protected:
  int pdpActivationResult = -1;
  bool unsynchronized = false;
  bool commandPending = false;
  GsmClient*    sockets[TINY_GSM_MUX_COUNT];
};

#endif
