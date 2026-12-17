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
    sock_available(0), prev_check(0), sock_connected(false), sock_closed(false), got_data(false) {}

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
    this->sock_closed = false;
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
    // maintain() may consume a close or PDP-loss notification.
    if (mux >= TINY_GSM_MUX_COUNT || at->sockets[mux] != this || sock_closed) return 0;
    return at->modemSend(buf, size, mux);
  }
  
  uint8_t socketId() const { return mux; }

  // Each h0 attempt uses a fresh socket and writes at most 1024 bytes.
  // Reserve enough for the command guard, prefix, fields and terminal response.
  int reportSocketValue(uint8_t parameter, uint32_t started, uint32_t budget) {
    if (parameter != 2 && parameter != 11 && parameter != 10) return -1;
    auto canQuery = [&]() {
      return at && mux < TINY_GSM_MUX_COUNT && at->sockets[mux] == this &&
             protocol == TCP && !sock_closed && !at->unsynchronized &&
             !sock_available && !rx.size() && at->connectRemaining(started, budget) >= 8000;
    };
    if (!canQuery() || !at->prepareCommand() || !canQuery()) return -1;
    AtCommand command;
    at->appendCommand(command, "AT+USOCTL=", mux, ',', parameter, GSM_NL);
    at->writeCommand(command);
    if (at->waitResponse(1000, GF(GSM_NL "+USOCTL:")) != 1) return -1;
    int id, param, value;
    if (!at->readNumber(',', 6, id) || !at->readNumber(',', 11, param) ||
        !at->readNumber('\n', 65535, value) || at->waitResponse() != 1) return -1;
    if (id != mux || param != parameter) {
      at->invalidateChannel();
      return -1;
    }
    return at->sockets[mux] == this && !sock_closed ? value : -1;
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
  bool            sock_closed; // Explicit close URC, distinct from not-yet-connected.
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

  // fallbackHost must outlive the modem (normally a string literal).
  TinyGsmSaraG450(Stream& stream, const char* fallbackHost = NULL, uint16_t fallbackPort = 0,
                  const char* initialAddress = NULL)
    : stream(stream), fallbackHost(fallbackHost), fallbackPort(fallbackPort)
  {
    if (validIPv4(initialAddress) && strcmp(initialAddress, "0.0.0.0") &&
        strcmp(initialAddress, "255.255.255.255")) strcpy(cachedAddress, initialAddress);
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

    if (!testAT(30000L)) {
      return false;
    }

    // Allow startup indications to settle before configuring the interface.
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

    sendAT(GF("+CMEE=2")); // Preserve extended errors in normal builds too.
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
    // Give one probe its entire response budget. Repeated short probes can
    // leave delayed OKs that are indistinguishable from the next command's OK.
    sendAT(GF(""));
    return waitResponse(timeout_ms) == 1;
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
  void resetChannel() { registrationReady = false; invalidateSockets(); unsynchronized = false; commandPending = false; idleResponse = ""; }

  void maintain() {
    if (unsynchronized) return;
    clearRxStreamBuffer(); // helps to process URCs
    for (int mux = 0; mux < TINY_GSM_MUX_COUNT; mux++) {
      GsmClient* sock = sockets[mux];
      if (sock && sock->got_data) {
        sock->got_data = false;
        // A data URC already supplies the unread byte count. Read it directly;
        // retain periodic USORD polling only when there is no advertised data.
        if (!sock->sock_available) {
          size_t available = modemGetAvailable(mux);
          if (sockets[mux] == sock) sock->sock_available = available;
        }
      }
    }
  }

  void clearRxStreamBuffer() {
    uint32_t start = millis();
    while (stream.available() && millis() - start < 100) {
      waitResponse(15, idleResponse, NULL, NULL, NULL);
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
      // UBX-18006165 table 15: assert PWR_ON low for at least two seconds.
      // Release the internally pulled-up input without driving it high.
      digitalWrite(TINY_GSM_PIN_POWER_ON, LOW);
      pinMode(TINY_GSM_PIN_POWER_ON, OUTPUT);
      delay(2500);
      pinMode(TINY_GSM_PIN_POWER_ON, INPUT);
      // G450 integration manual UBX-18046432 R09 section 1.6.1.3 requires
      // at least 5 s after V_INT rises before any AT command. V_INT is not
      // monitored here; wait 5 s after releasing PWR_ON.
      delay(5000);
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

  bool takeRegistrationReady() {
    clearRxStreamBuffer();
    bool ready = registrationReady;
    registrationReady = false;
    return ready;
  }

  RegStatus getGsmRegistrationStatus() {
    gsmStatus = REG_UNKNOWN;
    sendAT(GF("+CREG?"));
    return waitResponse(5000UL) == 1 ? gsmStatus : REG_UNKNOWN;
  }

  RegStatus getGprsRegistrationStatus() {
    packetStatus = REG_UNKNOWN;
    sendAT(GF("+CGREG?"));
    return waitResponse(5000UL) == 1 ? packetStatus : REG_UNKNOWN;
  }

  String getOperator(bool includeMode = false) {
    clearRxStreamBuffer();
    sendAT(GF("+COPS?"));
    if (waitResponse(GF(GSM_NL "+COPS:")) != 1) {
      return "";
    }
    String operatorFields = readTextUntil('\n');
    operatorFields.trim();
    if (waitResponse() != 1) return "";
    if (includeMode) return operatorFields;
    const char* fields = operatorFields.c_str();
    const char* begin = strchr(fields, '"');
    const char* end = begin ? strchr(begin + 1, '"') : NULL;
    if (!end) return "";
    return operatorFields.substring(begin + 1 - fields, end - fields);

  }

  /*
   * Generic network functions
   */

  // Get signal strenght. Saw this command taking 11 seconds to return.
  int16_t getSignalQuality(int* quality = NULL) {
    clearRxStreamBuffer();
    sendAT(GF("+CSQ"));
    if (waitResponse(30000, GF(GSM_NL "+CSQ:")) != 1) {
      return 99;
    }
    int res = readTextUntil(',').toInt();
    int ber = readTextUntil('\n').toInt();
    if (quality) *quality = ber;
    if (waitResponse() != 1) return 99;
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

  bool cellularFailure(const char* operation) {
    if (unsynchronized || !traceEnabled || !traceEnabled()) return false;
    traceLine("CEER after", operation);
    sendAT(GF("+CEER"));
    waitResponse(2000UL); // Capture the complete report before unrelated commands.
    return false;
  }

  bool gprsAttach() {
    clearRxStreamBuffer();
    sendAT(GF("+CGATT=1"));  // attach to GPRS
    if (waitResponse(360000UL) == 1) return true;
    return cellularFailure("CGATT=1");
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
    if (waitResponse(180000UL) != 1) return cellularFailure("UPSDA activation command");
    // G450 acknowledges first, then reports completion asynchronously with +UUPSDA.
    uint32_t start = millis();
    while (pdpActivationResult < 0 && !needsRecovery() && millis() - start < 180000UL)
      waitResponse(100, NULL, NULL);
    if (pdpActivationResult < 0) { invalidateChannel(); return false; }
    if (pdpActivationResult != 0) return cellularFailure("UUPSDA activation result");
    return isGprsConnected();
  }

  bool gprsDisconnect() {
    int active;
    if (!getPdpActive(active)) return false;
    invalidateSockets();
    if (active == 0) return true;
    sendAT(GF("+UPSDA=0,4"));
    if (waitResponse(40000UL) != 1) return false;

    // OK accepts the operation; the profile may remain active while it finishes.
    // Poll authoritative state instead of reissuing deactivation or changing APN.
    // Each final query is separately bounded (guard + fields + final response).
    const uint32_t start = millis();
    const uint32_t budget = 40000UL;
    DBG("PDP deactivation accepted; waiting for inactive profile");
    while (!needsRecovery() && millis() - start < budget) {
      if (!getPdpActive(active)) return false;
      if (active == 0) {
        DBG("PDP deactivation complete after ms:", millis() - start);
        return true;
      }
      const uint32_t pause = millis();
      while (!needsRecovery() && millis() - pause < 500 &&
             millis() - start < budget) {
        // Preserve split URCs across idle reads; never overlap AT transactions.
        waitResponse(50, idleResponse, NULL, NULL, NULL);
      }
    }
    DBG("PDP deactivation incomplete after ms:", millis() - start);
    // A valid active reply is not loss of AT synchronization. Let the caller's
    // existing recovery/backoff policy decide the next attempt.
    return false;
  }

  bool getPdpActive(int& active) {
    sendAT(GF("+UPSND=0,8"));
    if (waitResponse(GF("+UPSND: 0,8,")) != 1) return false;
    if (!readNumber('\n', 1, active)) return false;
    return waitResponse() == 1;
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

  // Read before USOCL (or another socket command) overwrites the error context.
  // u-blox AT manual R75 section 26.8: SARA-G4 supports action AT+USOER.
  void captureSocketError(const char* phase, uint8_t mux, int response) {
    socketErrorPhase = phase;
    socketError = -1;
    DBG("Socket failure phase=", phase, "mux=", mux, "response=", response);
    if (unsynchronized || (response != 2 && response != 3)) return;
    sendAT(GF("+USOER"));
    if (waitResponse(GF(GSM_NL "+USOER:")) != 1) return;
    int error;
    if (!readNumber('\n', 32767, error)) return;
    if (waitResponse() == 1) socketError = error;
    DBG("Socket error=", socketError);
  }

  static bool validIPv4(const char* address) {
    if (!address || !*address) return false;
    unsigned parts = 0, value = 0, digits = 0;
    for (const char* p = address; ; ++p) {
      if (*p >= '0' && *p <= '9') {
        if (++digits > 3) return false;
        value = value * 10 + (*p - '0');
        if (value > 255) return false;
      } else if (*p == '.' || *p == 0) {
        if (!digits || ++parts > 4) return false;
        if (!*p) return parts == 4;
        digits = value = 0;
      } else return false;
    }
  }

  bool resolveIPv4(const char* host, String& address, uint32_t timeout) {
    connectPhase = "dns";
    if (!host || !*host) return false;
    if (validIPv4(host)) { address = host; DBG("DNS literal:", address); return true; }
    // Do not interpolate arbitrary AT syntax into a quoted hostname.
    size_t length = 0;
    for (const char* p = host; *p; ++p) {
      if (++length > 253 || !((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z') ||
          (*p >= '0' && *p <= '9') || *p == '-' || *p == '.')) return false;
    }
    uint32_t start = millis();
    const unsigned maxAttempts = 3;
    for (unsigned attempt = 0; attempt < maxAttempts; ++attempt) {
      uint32_t remaining = connectRemaining(start, timeout);
      if (!remaining || unsynchronized) return false;
      DBG("DNS lookup:", host, "attempt=", attempt+1);
      sendAT(GF("+UDNSRN=0,\""), host, "\"");
      int response = waitResponse(remaining, GF(GSM_NL "+UDNSRN:"));
      bool failed = false;
      if (response != 1) {
        captureSocketError("dns", 255, response);
        failed = response == 2 || response == 3;
        if (!failed || unsynchronized) return false;
      } else {
        String result = readTextUntil('\n'); result.trim();
        if (result == "-1") {
          // Lookup failure is not parser corruption. Consume its terminal result
          // before retrying; silence/garbage still requires channel recovery.
          remaining = connectRemaining(start, timeout);
          if (!remaining) { invalidateChannel(); return false; }
          int terminal = waitResponse(TinyGsmMin<uint32_t>(remaining, 1000));
          if (terminal != 1 && terminal != 2 && terminal != 3) return false;
          failed = true;
          DBG("DNS negative result:", host);
        } else {
          // G450 firmware may echo the resolution type before the address.
          if (result.length() >= 2 && result[0] == '0' && result[1] == ',') {
            result = result.substring(2, result.length()); result.trim();
          }
          if (result.length() < 3 || result[0] != '"' || result[result.length()-1] != '"') {
            invalidateChannel(); return false;
          }
          address = result.substring(1, result.length()-1);
          if (!validIPv4(address.c_str()) || address == "0.0.0.0" || address == "255.255.255.255") {
            invalidateChannel(); return false;
          }
          if (waitResponse() != 1) return false;
          DBG("DNS resolved:", host, "->", address, "elapsed_ms=", millis()-start);
          return true;
        }
      }
      if (failed) {
        DBG("DNS lookup failed:", host, "attempt=", attempt+1);
        remaining = connectRemaining(start, timeout);
        if (attempt + 1 >= maxAttempts || remaining <= 1000 || unsynchronized) return false;
        DBG("DNS retry after 1000 ms");
        delay(1000);
        yield();
      }
    }
    return false;
  }

  static uint32_t connectRemaining(uint32_t start, uint32_t budget) {
    uint32_t elapsed = millis() - start;
    return elapsed < budget ? budget - elapsed : 0;
  }

  bool waitTcpEstablished(uint8_t mux, GsmClient* owner, uint32_t start, uint32_t budget) {
    connectPhase = "connect-pending";
    const uint32_t pendingStart = millis();
    auto finish = [&](const char* why) {
      tcp.exit = why;
      tcp.pendingMs = millis() - pendingStart;
      return strcmp(why, "established") == 0;
    };
    while (millis() - start < budget) {
      if (unsynchronized) return finish("at-unsynchronized");
      if (sockets[mux] != owner) return finish("socket-invalidated");
      if (owner->sock_closed) return finish("socket-closed");
      uint32_t remaining = connectRemaining(start, budget);
      if (!remaining) break;
      sendAT(GF("+USOCTL="), mux, ",10");
      int response = waitResponse(TinyGsmMin<uint32_t>(remaining, 1000), GF(GSM_NL "+USOCTL:"));
      if (response != 1) { captureSocketError("connect-state", mux, response); return finish(unsynchronized ? "at-unsynchronized" : "state-query-error"); }
      int id, parameter, state;
      if (!readNumber(',', 6, id) || !readNumber(',', 10, parameter) ||
          !readNumber('\n', 10, state)) return finish("invalid-state-reply");
      if (waitResponse() != 1) return finish(unsynchronized ? "at-unsynchronized" : "state-terminal-error");
      if (id != mux || parameter != 10) { invalidateChannel(); return finish("state-reply-mismatch"); }
      if (tcp.first < 0) tcp.first = state;
      tcp.last = state;
      if (owner->sock_closed) return finish("socket-closed");
      if (state == 4) return finish(millis()-start < budget ? "established" : "deadline"); // ESTABLISHED, not merely nonzero.
      if (state != 2 && state != 3) return finish("terminal-state"); // Only SYN_SENT/SYN_RCVD are pending.
      if (millis()-start >= budget) break;
      delay(TinyGsmMin<uint32_t>(250, connectRemaining(start, budget)));
      yield();
    }
    DBG("TCP connect deadline expired");
    return finish("deadline");
  }

  bool modemConnect(const char* host, uint16_t port, uint8_t* mux,
                    bool ssl = false, int timeout_s = 120, SocketProtocol protocol = TCP, GsmClient* owner = NULL)
  {
    DBG("> modemConnect");
    socketError = -1;
    tcp = TcpDiagnostic();
    socketErrorPhase = "none";
    connectPhase = "start";
    usedDnsFallback = false;
    if (timeout_s <= 0 || unsynchronized) return false;
    uint32_t timeout_ms = (uint32_t)(timeout_s > 120 ? 120 : timeout_s)*1000UL;
    uint32_t connectStart = millis();
    String resolved;
    // Preserve TLS hostname semantics. Plain TCP/UDP resolve explicitly before
    // allocating a socket, so a DNS failure cannot masquerade as a connect error.
    const bool cacheEndpoint = !ssl && protocol == TCP && fallbackHost && host &&
                               port == fallbackPort && strcmp(host, fallbackHost) == 0 &&
                               !validIPv4(host);
    bool dnsOk = ssl || resolveIPv4(host, resolved, timeout_ms);
    tcp.afterDnsMs = connectRemaining(connectStart, timeout_ms);
    if (!dnsOk) {
      if (!cacheEndpoint || unsynchronized || !cachedAddress[0]) return false;
      // A cached IP only helps with DNS. Check registration and PDP first.
      int active = 0;
      if (!connectRemaining(connectStart, timeout_ms) || !isNetworkGprsConnected() ||
          unsynchronized || !connectRemaining(connectStart, timeout_ms) ||
          !getPdpActive(active) || active != 1)
        return false;
      resolved = cachedAddress;
      usedDnsFallback = true;
      socketError = -1;
    } else if (cacheEndpoint) {
      // Remember a valid DNS answer even if this TCP attempt subsequently fails.
      strcpy(cachedAddress, resolved.c_str());
    }
    const char* destination = ssl ? host : resolved.c_str();
    if (validIPv4(destination)) strcpy(tcp.ip, destination);
    if (millis()-connectStart >= timeout_ms) return false;
    connectPhase = "create";

    sendAT(GF("+USOCR="), protocol);  // create a socket
    int createResponse = waitResponse(GF(GSM_NL "+USOCR:"));
    if (createResponse != 1) {
      captureSocketError("create", 255, createResponse);  // reply is +USOCR: ## of socket created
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
    owner->sock_closed = false;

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
    connectPhase = "connect";
    if (millis()-connectStart >= timeout_ms) return false;
    DBG("TCP/UDP destination:", destination, "port=", port);
    sendAT(GF("+USOCO="), *mux, ",\"", destination, "\",", port);
    int rsp = waitResponse(connectRemaining(connectStart, timeout_ms));
    if (rsp != 1) {
      captureSocketError("connect", *mux, rsp);
      if (protocol != TCP || socketError != 115 || unsynchronized ||
          !waitTcpEstablished(*mux, owner, connectStart, timeout_ms)) return false;
    }

    /*
      After a connect we can't immediately write data or else we get:
      -> AT+USOWR=0,3
      -> CME ERROR: Operation not allowed
      Wait for socket read command to return a valid before continuing
    */
    if (owner->sock_closed) return false;
    connectPhase = "read-ready";
    uint32_t startMillis = millis();
    while(millis() - startMillis < 30000 && millis()-connectStart < timeout_ms) { // sockets[*mux]->_timeout wasn't long enough for AWS S3
      sendAT(GF("+USORD="), *mux, ",0");
      rsp = waitResponse(TinyGsmMin<uint32_t>(1000, connectRemaining(connectStart, timeout_ms)), GF(GSM_NL "+USORD:"));
      if (rsp == 1) {
        int replyMux, count;
        if (!readNumber(',', 6, replyMux) || !readAvailableLength(count)) return false;
        if (replyMux != *mux) { invalidateChannel(); return false; }
        if (waitResponse() != 1) return false;

        // Connected and can read
        if (owner->sock_closed || millis()-connectStart >= timeout_ms) return false;
        connectPhase = "ready";
        DBG("< modemConnect");
        return true;
      } else {
        DBG("Read result is ERROR");
      }
      if (needsRecovery()) return false;
      delay(200);
      yield();
    }

    captureSocketError("read-ready", *mux, rsp);
    DBG("< modemConnect: can't read timeout");
    return false;
  }

  bool modemDisconnect(uint8_t mux) {
    if (mux >= TINY_GSM_MUX_COUNT || unsynchronized) return false;
    if (sockets[mux] && sockets[mux]->sock_closed) return true;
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
    GsmClient* owner = sockets[mux];
    if (owner->sock_closed) return 0;
    DBG("> modemSend");
    AtCommand command;
    appendCommand(command, "AT+USOWR=", mux, ',', len, GSM_NL);
    if (!prepareCommand()) return 0;
    // The guard can consume a close/PDP URC after write() checked the socket.
    // Revalidate after the guard, with no further RX processing before transmit.
    if (sockets[mux] != owner || owner->sock_closed) {
      DBG("Socket write skipped: socket closed or invalidated during guard");
      return 0;
    }
    writeCommand(command);
    int response = waitResponse(GF("@"));
    if (response != 1) {
      captureSocketError("USOWR-prompt", mux, response);
      DBG("< modemSend: Result not @");
      return 0;
    }
    // 50ms delay, see AT manual section 25.10.4
    delay(50);
    if (stream.write((const uint8_t*)buff, len) != len) { invalidateChannel(); return 0; }
    stream.flush();
    response = waitResponse(GF(GSM_NL "+USOWR:"));
    if (response != 1) {
      captureSocketError("USOWR-result", mux, response);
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
    int response = waitResponse(GF(GSM_NL "+USORD:"));
    if (response != 1) { captureSocketError("USORD", mux, response); return 0; }
    int replyMux, len;
    if (!readNumber(',', 6, replyMux) || !readNumber(',', size, len)) return 0;
    if (replyMux != mux || len < 0 || (size_t)len > size || !expectByte('"')) {
      invalidateChannel();
      return 0;
    }
    uint32_t start = millis();
    for (int i = 0; i < len; ++i) {
      while (!stream.available() && millis() - start < sock->_timeout) TINY_GSM_YIELD();
      int c = readStreamByte();
      if (c < 0 || millis() - start >= sock->_timeout) { invalidateChannel(); return 0; }
      sock->rx.put((uint8_t)c);
    }
    if (!expectByte('"')) { invalidateChannel(); return 0; }
    // Account for this read before parsing its final result. A UUSORD between
    // the data and OK describes the bytes still buffered after this read and
    // must replace this estimate, not have the old read length subtracted again.
    sock->sock_available = sock->sock_available > len ? sock->sock_available - len : 0;
    if (waitResponse() != 1) { invalidateChannel(); return 0; }
    return len;
  }

  size_t modemGetAvailable(uint8_t mux) {
    if (mux >= TINY_GSM_MUX_COUNT || !sockets[mux] || unsynchronized) return 0;
    DBG("> modemAvailable");
    // Data can arrive during the pre-command guard. Its URC already answers
    // this question; do not send a redundant query straight after that URC.
    AtCommand query;
    appendCommand(query, "AT+USORD=", mux, ",0", GSM_NL);
    if (!prepareCommand() || !sockets[mux]) return 0;
    if (sockets[mux]->sock_available) return sockets[mux]->sock_available;
    if (sockets[mux]->sock_closed) return 0;
    writeCommand(query);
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

    // Close URCs and explicit USORD errors update connection state. Avoid an
    // additional USOCTL query for every empty poll: incoming data can arrive
    // while that query is outstanding. Preserve a URC received after the reply.
    if (!sockets[mux] || unsynchronized) return 0;
    if (sockets[mux]->got_data && sockets[mux]->sock_available > result)
      result = sockets[mux]->sock_available;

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

  // Build the complete command before touching UART. Fragment delays widened
  // the window in which a modem URC could collide with a partially sent command.
  class AtCommand : public Print {
   public:
    using Print::write;
    uint8_t bytes[512];
    size_t length = 0;
    bool overflow = false;
    size_t write(uint8_t c) override {
      if (length == sizeof(bytes)) { overflow = true; return 0; }
      bytes[length++] = c;
      return 1;
    }
  };

  template<typename T> void appendCommand(AtCommand& out, T last) { out.print(last); }
  template<typename T, typename... Args>
  void appendCommand(AtCommand& out, T head, Args... tail) {
    out.print(head); appendCommand(out, tail...);
  }

  int readStreamByte() {
    int c = stream.read();
    if (c >= 0) {
      lastRxActivity = millis();
      if (traceReply) recordTraceByte(c);
    }
    return c;
  }

  bool prepareCommand() {
    if (unsynchronized) return false;
    if (commandPending) { invalidateChannel(); return false; }
    // Give buffered URCs time to arrive and require 25ms of actual receive quiet.
    // Preserve incomplete URC prefixes across idle polls; never transmit into a
    // truncated notification or let continuous unsolicited traffic wait forever.
    // The 500ms idle retry window also bounds parsing an incomplete URC field.
    uint32_t start = millis();
    commandGuardActive = true;
    commandGuardStart = start;
    do {
      waitResponse(25, idleResponse, NULL, NULL, NULL);
      if (unsynchronized) { commandGuardActive = false; return false; }
      if (!stream.available() && !idleResponse.length() && millis()-lastRxActivity >= 25) {
        commandGuardActive = false;
        return true;
      }
    } while (millis()-start < 500);
    commandGuardActive = false;
    DBG("AT command guard failed: receive stream not quiet/complete");
    invalidateChannel();
    return false;
  }

  template<typename... Args>
  void sendAT(Args... cmd) {
    if (unsynchronized) return;
    AtCommand out;
    appendCommand(out, "AT", cmd..., GSM_NL);
    if (out.overflow) { invalidateChannel(); return; }
    if (!prepareCommand()) return;
    writeCommand(out);
  }

  void recordTraceByte(int c) {
    if (c == '\n') {
      rxTrace[rxTraceSize] = 0;
      if (!skipTraceLine && rxTraceSize && traceEnabled() &&
          (rxTrace[0] == '+' || !strcmp(rxTrace,"OK") || !strcmp(rxTrace,"ERROR")))
        traceLine("RX", rxTrace);
      rxTraceSize = 0;
      skipTraceLine = false;
    } else if (c != '\r') {
      if (c < 32 || c > 126 || rxTraceSize == sizeof(rxTrace)-1) skipTraceLine = true;
      else rxTrace[rxTraceSize++] = c;
    }
  }

  void traceCommand(const AtCommand& out) {
    traceReply = false;
    rxTraceSize = 0;
    skipTraceLine = false;
    if (!traceEnabled || !traceEnabled()) return;
    // Only copy arguments and trace responses for diagnostic commands. Other
    // commands can carry credentials, meter data, SMS or binary OTA content.
    char name[24];
    size_t n = 0;
    while (n < out.length && n < sizeof(name)-1 &&
           ((out.bytes[n] >= 'A' && out.bytes[n] <= 'Z') ||
            (out.bytes[n] >= '0' && out.bytes[n] <= '9') || out.bytes[n] == '+')) {
      name[n] = out.bytes[n]; ++n;
    }
    name[n] = 0;
    const char* const safe[] = {"AT","AT+CREG","AT+CGREG","AT+CGATT","AT+CSQ","AT+COPS",
      "AT+UPSND","AT+UPSDA","AT+CEER","AT+CMEE","AT+UDNSRN","AT+USOCR","AT+USOCO",
      "AT+USOCTL","AT+USOER","AT+USOCL"};
    for (const char* allowed : safe) {
      if (!strcmp(name,allowed) && out.length >= 2 && out.length-2 < sizeof(rxTrace)) {
        memcpy(rxTrace,out.bytes,out.length-2);
        rxTrace[out.length-2] = 0;
        traceLine("TX",rxTrace);
        traceReply = true;
        return;
      }
    }
    if ((!strcmp(name,"AT+USOWR") || !strcmp(name,"AT+USORD")) &&
        out.length >= 2 && out.length-2 < sizeof(rxTrace)) {
      // These command lines carry socket ID and byte count. The subsequent
      // raw UART write/read carries the payload and remains outside the trace.
      memcpy(rxTrace,out.bytes,out.length-2);
      rxTrace[out.length-2] = 0;
      traceLine("TX",rxTrace);
    } else {
      traceLine("TX opcode",name);
    }
  }

  void writeCommand(const AtCommand& out) {
    if (unsynchronized) return;
    if (out.overflow || commandPending) { invalidateChannel(); return; }
    commandPending = true;
    if (stream.write(out.bytes, out.length) != out.length) { invalidateChannel(); return; }
    stream.flush();
    traceCommand(out);
    TINY_GSM_YIELD();
  }

  uint32_t readBudget(uint32_t timeout) const {
    if (!commandGuardActive) return timeout;
    uint32_t elapsed = millis() - commandGuardStart;
    if (elapsed >= 500) return 0;
    return TinyGsmMin(timeout, (uint32_t)(500-elapsed));
  }

  String readTextUntil(char delimiter) {
    String result;
    uint32_t start = millis();
    uint32_t budget = readBudget(1000);
    while (millis() - start < budget && result.length() < 1024) {
      int c = readStreamByte();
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
    if (readStreamByte() == expected) return true;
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
    uint32_t budget = readBudget(1000);
    value = 0;
    bool digit = false, trailing = false;
    unsigned count = 0;
    while (millis() - start < budget && count < 16) {
      int c = readStreamByte();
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
    uint32_t budget = readBudget(timeout_ms);
    while (millis() - startMillis < budget) {
      while (millis() - startMillis < budget && !stream.available()) {
        TINY_GSM_YIELD();
      }
      if (readStreamByte() == c) {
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
        int a = readStreamByte();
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
            String detail = readTextUntil('\n');
            detail.trim();
            snprintf(lastCme, sizeof(lastCme), "%s", detail.c_str());
            cmeAt = millis();
            if (!traceReply && traceEnabled && traceEnabled()) traceLine("CME ERROR", detail.c_str());
          }
          goto finish;
        } else if (r4 && data.endsWith(r4)) {
          index = 4;
          goto finish;
        } else if (r5 && data.endsWith(r5)) {
          index = 5;
          goto finish;
        } else if (data.endsWith(GF(GSM_NL "+CGREG:")) || data.endsWith(GF(GSM_NL "+CREG:"))) {
          bool packet = data.endsWith(GF("+CGREG:"));
          String line = readTextUntil('\n');
          line.trim();
          const char* field = line.c_str();
          const char* comma = strchr(field, ',');
          // Mode 1 query replies contain mode,status. Notifications contain status alone.
          if (comma) field = comma + 1;
          while (*field == ' ') ++field;
          if (*field >= '0' && *field <= '5' && !field[1]) {
            RegStatus status = static_cast<RegStatus>(*field - '0');
            (packet ? packetStatus : gsmStatus) = status;
            if (!comma && (status == REG_OK_HOME || status == REG_OK_ROAMING)) registrationReady = true;
          }
          data = "";
        } else if (data.endsWith(GF("+UUSORD:"))) {
          int mux, len;
          if (!readNumber(',', 6, mux) || !readNumber('\n', 65535, len)) goto finish;
          if (mux >= 0 && mux < TINY_GSM_MUX_COUNT && sockets[mux]) {
            sockets[mux]->got_data = true;
            sockets[mux]->sock_available = len;
          }
          data = "";
          stream.flush(); // Finish buffered tracing before interleaved diagnostics.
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
            sockets[mux]->sock_closed = true;
          }
          data = "";
          stream.flush();
          DBG("### URC Sock Closed: ", mux);
        }
      }
    } while (millis() - startMillis < timeout_ms);
finish:
    // A trace stream may batch RX bytes; finish its record before diagnostics or
    // the next transaction. On an ordinary UART, TX was already flushed by sendAT.
    stream.flush();
    if (index && (data.endsWith(GFP(GSM_OK)) || data.endsWith(GFP(GSM_ERROR)) || index == 3)) commandPending = false;
    bool pendingTimeout = !index && commandPending;
    if (pendingTimeout) invalidateChannel();
    if (!index) {
      bool idlePoll = !commandPending && !r1 && !r2 && !r3 && !r4 && !r5;
      if (idlePoll) {
        // Keep a fragment until its newline arrives on a later idle poll. Empty
        // lines and complete unknown URCs may be discarded, partial ones may not.
        if (data.endsWith("\n")) data = "";
      } else {
        data.trim();
        if (data.length()) DBG("### Unhandled:", data);
        else if (pendingTimeout) DBG("### pending AT command timeout; channel invalidated");
        data = "";
      }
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
  struct TcpDiagnostic {
    const char* exit = "not-polled";
    int8_t first = -1, last = -1;
    uint32_t pendingMs = 0, afterDnsMs = 0;
    char ip[16] = {};
  };
  const TcpDiagnostic& tcpDiagnostic() const { return tcp; }
  const char* lastSocketErrorPhase() const { return socketErrorPhase; }
  void setChatTrace(bool (*enabled)(), void (*sink)(const char*, const char*)) {
    traceEnabled = sink ? enabled : NULL;
    traceLine = sink;
  }
  bool lastConnectUsedDnsFallback() const { return usedDnsFallback; }
  int lastSocketError() const { return socketError; }
  const char* lastConnectPhase() const { return connectPhase; }
  const char* lastCmeError() const { return lastCme; }
  uint32_t lastCmeMillis() const { return cmeAt; }
  Stream&       stream;

protected:
  bool usedDnsFallback = false;
  const char* const fallbackHost;
  const uint16_t fallbackPort;
  char cachedAddress[16] = {};
  const char* connectPhase = "idle";
  char lastCme[64] = {};
  uint32_t cmeAt = 0;
  TcpDiagnostic tcp;
  const char* socketErrorPhase = "none";
  bool (*traceEnabled)() = NULL;
  void (*traceLine)(const char*, const char*) = NULL;
  bool traceReply = false;
  char rxTrace[128];
  size_t rxTraceSize = 0;
  bool skipTraceLine = false;
  int socketError = -1;
  int pdpActivationResult = -1;
  bool unsynchronized = false;
  bool commandPending = false;
  uint32_t lastRxActivity = 0;
  uint32_t commandGuardStart = 0;
  bool commandGuardActive = false;
  RegStatus gsmStatus = REG_UNKNOWN, packetStatus = REG_UNKNOWN;
  bool registrationReady = false;
  String idleResponse;
  GsmClient*    sockets[TINY_GSM_MUX_COUNT];
};

#endif
