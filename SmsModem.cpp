#include "SmsModem.h"
#include "PhoneLink.h"
#include "config.h"

#include <stdio.h>
#include <string.h>

namespace sms {
namespace {

HardwareSerial modem(2);
phone::Location incidentFix = {};
char alertContact[phone::CONTACT_BYTES] = {};
bool testAlert = false;

EventPhase eventPhase = EVENT_NONE;

enum SmsOutcome : uint8_t { SMS_NONE, SMS_ACCEPTED, SMS_UNCERTAIN, SMS_FAILED, SMS_DRYRUN };
SmsOutcome lastSmsOutcome = SMS_NONE;

enum ModemState : uint8_t {
  MODEM_IDLE, CHECK_AT, ECHO_OFF, CHECK_PIN, CHECK_NETWORK,
  TEXT_MODE, CHARSET_MODE, SMS_PROMPT, SMS_RESULT, ABORT_SMS
};
ModemState modemState = MODEM_IDLE;
bool transactionActive = false;
bool bodyStarted = false, bodyCommitted = false;
bool replyOK = false, replyReady = false, replyRegistered = false;
bool replyError = false;
bool replyOverflow = false;
size_t txLength = 0, txPosition = 0, replyLength = 0;
char txBuffer[192], smsBody[161], replyLine[128];
ModemState lastSmsFailedStep = MODEM_IDLE;
char lastSmsErrorReply[sizeof(replyLine)] = {};
uint32_t modemAt = 0, modemTimeout = 0;

void formMessage() {
  const char *prefix = testAlert ? "TEST - " : "";
  if (incidentFix.valid) {
    snprintf(smsBody, sizeof(smsBody),
             "%sPossible accident detected.\n"
             "Coordinates: %.6f, %.6f\n"
             "Copy and paste the coordinates into Google Maps to see the location.",
             prefix, incidentFix.lat, incidentFix.lon);
  } else {
    snprintf(smsBody, sizeof(smsBody),
             "%sPossible accident detected. Location: unavailable", prefix);
  }
  Serial.printf("SMS body: %s\n", smsBody);
}

void queueCommand(ModemState state, const char *command, uint32_t timeout) {
  strncpy(txBuffer, command, sizeof(txBuffer) - 1);
  txBuffer[sizeof(txBuffer) - 1] = '\0';
  txLength = strlen(txBuffer);
  txPosition = 0;
  replyLength = 0;
  replyOverflow = false;
  replyOK = replyReady = replyRegistered = false;
  replyError = false;
  modemState = state;
  modemTimeout = timeout;
  modemAt = millis();
}

void acquireModem() {
  for (unsigned i = 0; i < 256 && modem.available(); ++i) modem.read();
  transactionActive = true;
  bodyStarted = bodyCommitted = false;
  queueCommand(CHECK_AT, "AT\r", 2000);
}

void releaseModem() {
  transactionActive = false;
  modemState = MODEM_IDLE;
  txLength = txPosition = 0;
}

void finishSMS(SmsOutcome outcome) {
  lastSmsOutcome = outcome;
  if (outcome == SMS_ACCEPTED)
    Serial.println("SMS +CMGS accepted; NOT proof of recipient delivery.");
  else if (outcome == SMS_UNCERTAIN)
    Serial.println("SMS ambiguous after body start; NEVER retransmitting submission.");
  else if (outcome == SMS_DRYRUN)
    Serial.println("DRY RUN SMS: not transmitted, not accepted, not delivered.");
  else if (bodyCommitted)
    Serial.println("SMS rejected at submission; no automatic retry.");
  else
    Serial.println("SMS failed before submission; no automatic retry.");

  releaseModem();
  eventPhase = EVENT_DONE;
}

void modemFailure() {
  lastSmsFailedStep = modemState;
  Serial.printf("Modem failed at step %u (%s).\n", unsigned(modemState),
                replyError ? "error response" : "missing expected response");
  const bool rejected = modemState == SMS_RESULT && bodyCommitted &&
      strncmp(lastSmsErrorReply, "+CMS ERROR:", 11) == 0;
  finishSMS(bodyCommitted && !rejected ? SMS_UNCERTAIN : SMS_FAILED);
}

void processReplyLine() {
  if (replyOverflow) return;
  replyLine[replyLength] = '\0';
  if (!strcmp(replyLine, "OK")) replyOK = true;
  if (modemState == CHECK_PIN && !strcmp(replyLine, "+CPIN: READY"))
    replyReady = true;
  if (modemState == CHECK_NETWORK && !strncmp(replyLine, "+CREG:", 6)) {
    int n, registration;
    if (sscanf(replyLine + 6, " %d,%d", &n, &registration) == 2)
      replyRegistered = registration == 1 || registration == 5;
  }
  if (!strcmp(replyLine, "ERROR") ||
      !strncmp(replyLine, "+CME ERROR:", 11) ||
      !strncmp(replyLine, "+CMS ERROR:", 11)) {
    memcpy(lastSmsErrorReply, replyLine, replyLength + 1);
    Serial.println(replyLine);
    replyError = true;
  }
  if (modemState == SMS_RESULT && bodyCommitted &&
      !strncmp(replyLine, "+CMGS:", 6)) {
    int reference;
    char extra;
    if (sscanf(replyLine + 6, " %d %c", &reference, &extra) == 1 && reference >= 0)
      finishSMS(SMS_ACCEPTED);
  }
}

}  // namespace

void begin() {
  // Initialize the modem UART only in builds that can send real SMS.
  if (MODEM_ENABLED) {
    modem.begin(MODEM_BAUD, SERIAL_8N1, MODEM_RECEIVE_PIN, MODEM_TRANSMIT_PIN);
  }
}

void prepareAlert(uint32_t now, bool isTest) {
  eventPhase = EVENT_NONE;
  // Capture the location and recipient when the countdown starts.
  incidentFix = phone::freshLocation(now);
  phone::copyContact(alertContact);
  testAlert = isTest;
}

void clearEvent() {
  eventPhase = EVENT_NONE;
}

void cancelEvent() {
  eventPhase = EVENT_DONE;
}

bool active() {
  return transactionActive;
}

EventPhase phase() {
  return eventPhase;
}

unsigned outcome() {
  return lastSmsOutcome;
}

void sendAlert(bool allowed) {
  eventPhase = INITIAL_SMS;
  lastSmsOutcome = SMS_NONE;
  lastSmsFailedStep = MODEM_IDLE;
  lastSmsErrorReply[0] = '\0';
  Serial.println("Uncancelled warning: sending one SMS.");
  if (!allowed || !phone::isValidNumber(alertContact)) {
    formMessage();
    finishSMS(SMS_DRYRUN);
    return;
  }
  acquireModem();
}

void service(uint32_t now) {
  if (!transactionActive) return;
  // Hardware FIFO writes only when space exists. No flush(), delay(), blocking
  // response waits or long UART reads; sensing/button service runs every pass.
  if (txPosition < txLength && modem.availableForWrite() > 0) {
    uint8_t byte = uint8_t(txBuffer[txPosition++]);
    modem.write(byte);
    if (modemState == SMS_RESULT && byte == 26) bodyCommitted = true;
  }
  for (unsigned i = 0; i < 64 && transactionActive && modem.available(); ++i) {
    char c = modem.read();
    if (modemState == SMS_PROMPT && c == '>' && txPosition == txLength) {
      formMessage();
      bodyStarted = true;
      queueCommand(SMS_RESULT, "", 65000);
      size_t n = strlen(smsBody);
      memcpy(txBuffer, smsBody, n);
      txBuffer[n] = char(26);
      txLength = n + 1;
      txPosition = 0;
      continue;
    }
    if (c == '\r') continue;
    if (c == '\n') {
      if (replyLength) processReplyLine();
      replyLength = 0;
      replyOverflow = false;
    } else if (replyLength < sizeof(replyLine) - 1) {
      replyLine[replyLength++] = c;
    } else replyOverflow = true;
  }
  if (!transactionActive) return;
  if (replyError && modemState != ABORT_SMS) {
    modemFailure();
    return;
  }
  if (txPosition == txLength) {
    switch (modemState) {
      case CHECK_AT:
        if (replyOK) queueCommand(ECHO_OFF, "ATE0\r", 2000);
        break;
      case ECHO_OFF:
        if (replyOK) queueCommand(CHECK_PIN, "AT+CPIN?\r", 3000);
        break;
      case CHECK_PIN:
        if (replyOK && replyReady) queueCommand(CHECK_NETWORK, "AT+CREG?\r", 3000);
        else if (replyOK) modemFailure();
        break;
      case CHECK_NETWORK:
        if (replyOK && replyRegistered) queueCommand(TEXT_MODE, "AT+CMGF=1\r", 2000);
        else if (replyOK) modemFailure();
        break;
      case ABORT_SMS:
        if (replyOK || replyError) finishSMS(SMS_FAILED);
        break;
      case TEXT_MODE:
        if (replyOK) queueCommand(CHARSET_MODE, "AT+CSCS=\"GSM\"\r", 2000);
        break;
      case CHARSET_MODE:
        if (replyOK) {
          char command[40];
          snprintf(command, sizeof(command), "AT+CMGS=\"%s\"\r", alertContact);
          queueCommand(SMS_PROMPT, command, 5000);
        }
        break;
      default: break;
    }
  }
  if (transactionActive && millis() - modemAt >= modemTimeout) {
    if (modemState == ABORT_SMS) finishSMS(SMS_FAILED);
    else modemFailure();
  }
}

void stop() {
  if (!transactionActive) eventPhase = EVENT_DONE;
  else if (bodyStarted)
    Serial.println("Body already started: bounded completion only; cannot recall or resubmit.");
  else queueCommand(ABORT_SMS, "\x1b\r", 2000);
}

void reportDiagnostic() {
  if (lastSmsFailedStep != MODEM_IDLE) {
    Serial.printf("SMS diagnostic: step=%u Ctrl-Z queued=%u reply=%s\n",
                  unsigned(lastSmsFailedStep), unsigned(bodyCommitted),
                  lastSmsErrorReply[0] ? lastSmsErrorReply : "missing expected response");
  }
}

}  // namespace sms
