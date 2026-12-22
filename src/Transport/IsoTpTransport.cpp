#include "IsoTpTransport.h"

namespace openobd2 {
namespace {
const uint8_t kFrameSize = 8;
const uint8_t kMaxPayload = 255;
}

IsoTpTransport::IsoTpTransport(ICanDriver& can, const IsoTpConfig& config)
    : can_(can), config_(config), lastResponseCanId_(0), hasLastResponseCanId_(false) {}

bool IsoTpTransport::setProtocol(uint8_t protocol) {
  // This transport implements only protocol 6 addressing. The CAN driver must
  // separately be configured for 500 kbit/s; this hook cannot change its bitrate.
  return protocol == 6 && !config_.extendedId;
}

bool IsoTpTransport::getProtocol(uint8_t& protocol) const {
  if (config_.extendedId) return false;
  protocol = 6;
  return true;
}

bool IsoTpTransport::getLastResponseCanId(uint32_t& canId) const {
  if (!hasLastResponseCanId_) return false;
  canId = lastResponseCanId_;
  return true;
}

bool IsoTpTransport::validResponseId(const CanFrame& frame) const {
  return isValidClassicCanFrame(frame) && !frame.extended && !frame.remote &&
         frame.length == kFrameSize && frame.id >= config_.responseIdMin &&
         frame.id <= config_.responseIdMax;
}

bool IsoTpTransport::waitFrame(CanFrame& frame, uint32_t started,
                               uint32_t timeoutMs) {
  const uint32_t elapsed = can_.millis() - started;
  if (elapsed >= timeoutMs) return false;
  return can_.receive(frame, timeoutMs - elapsed);
}

bool IsoTpTransport::sendFlowControl(uint32_t responseId) {
  if (responseId < 8U) return false;
  CanFrame frame = {};
  frame.id = responseId - 8U;
  frame.length = kFrameSize;
  frame.extended = config_.extendedId;
  frame.data[0] = 0x30;
  frame.data[1] = config_.blockSize;
  frame.data[2] = config_.separationTimeMs;
  return isValidClassicCanFrame(frame) && !frame.remote && can_.send(frame);
}

bool IsoTpTransport::waitForFlowControl(CanFrame& frame, uint32_t started,
                                         uint32_t timeoutMs) {
  // ISO-TP permits a receiver to ask the sender to wait. Bound WAIT frames so
  // a misbehaving ECU cannot keep a transaction alive indefinitely.
  uint8_t waitCount = 0;
  while (waitFrame(frame, started, timeoutMs)) {
    if (!isValidClassicCanFrame(frame) || frame.extended || frame.remote ||
        frame.length != kFrameSize || frame.id < config_.responseIdMin ||
        frame.id > config_.responseIdMax || (frame.data[0] >> 4U) != 3U) {
      continue;
    }
    const uint8_t flowStatus = frame.data[0] & 0x0FU;
    if (flowStatus == 0) return true;  // Continue To Send.
    if (flowStatus == 1 && ++waitCount <= 3) continue;  // WAIT.
    // Overflow (2), reserved statuses, or excessive WAIT frames abort safely.
    return false;
  }
  return false;
}

bool IsoTpTransport::applySeparationTime(uint8_t encodedStmin) {
  if (encodedStmin <= 0x7FU) {
    if (encodedStmin != 0) can_.delayMs(encodedStmin);
    return true;
  }
  if (encodedStmin >= 0xF1U && encodedStmin <= 0xF9U) {
    can_.delayUs(static_cast<uint16_t>(encodedStmin & 0x0FU) * 100U);
    return true;
  }
  // 0x80-0xF0 and 0xFA-0xFF are reserved STmin encodings.
  return false;
}

bool IsoTpTransport::exchange(const uint8_t* request, uint8_t requestLength,
                              uint8_t* response, uint8_t responseCapacity,
                              uint8_t& responseLength, uint32_t timeoutMs) {
  responseLength = 0;
  hasLastResponseCanId_ = false;
  lastResponseCanId_ = 0;
  if (!request || requestLength == 0 || !response || responseCapacity == 0 ||
      requestLength > kMaxPayload || timeoutMs == 0 || config_.extendedId ||
      config_.requestId > 0x7FFUL || config_.responseIdMin > 0x7FFUL ||
      config_.responseIdMax > 0x7FFUL ||
      config_.responseIdMin > config_.responseIdMax || config_.responseIdMin < 8U) {
    return false;
  }

  CanFrame tx = {};
  tx.id = config_.requestId;
  tx.length = kFrameSize;
  tx.extended = false;

  if (requestLength <= 7) {
    tx.data[0] = requestLength;
    for (uint8_t i = 0; i < requestLength; ++i) tx.data[i + 1] = request[i];
    if (!isValidClassicCanFrame(tx) || !can_.send(tx)) return false;
  } else {
    tx.data[0] = static_cast<uint8_t>(0x10U | (requestLength >> 8U));
    tx.data[1] = requestLength;
    for (uint8_t i = 0; i < 6; ++i) tx.data[i + 2] = request[i];
    if (!isValidClassicCanFrame(tx) || !can_.send(tx)) return false;

    const uint32_t txStarted = can_.millis();
    CanFrame fc = {};
    if (!waitForFlowControl(fc, txStarted, timeoutMs)) return false;
    uint8_t blockSize = fc.data[1];
    uint8_t sentInBlock = 0;
    uint8_t seq = 1;
    uint16_t offset = 6;
    while (offset < requestLength) {
      if (!applySeparationTime(fc.data[2])) return false;
      CanFrame cf = {};
      cf.id = tx.id;
      cf.length = kFrameSize;
      cf.data[0] = static_cast<uint8_t>(0x20U | (seq & 0x0FU));
      uint8_t count = 0;
      while (count < 7 && offset < requestLength) {
        cf.data[count + 1] = request[offset++];
        ++count;
      }
      while (count < 7) cf.data[count++ + 1] = 0x00;
      if (!isValidClassicCanFrame(cf) || !can_.send(cf)) return false;
      seq = static_cast<uint8_t>((seq + 1U) & 0x0FU);
      ++sentInBlock;
      if (blockSize != 0 && sentInBlock >= blockSize && offset < requestLength) {
        const uint32_t fcStarted = can_.millis();
        if (!waitForFlowControl(fc, fcStarted, timeoutMs)) return false;
        blockSize = fc.data[1];
        sentInBlock = 0;
      }
    }
  }

  const uint32_t started = can_.millis();
  CanFrame frame = {};
  while (waitFrame(frame, started, timeoutMs)) {
    if (!validResponseId(frame)) continue;
    const uint8_t pciType = static_cast<uint8_t>(frame.data[0] >> 4U);
    if (pciType == 0) {
      const uint8_t length = static_cast<uint8_t>(frame.data[0] & 0x0FU);
      if (length == 0 || length > 7 || length > responseCapacity) return false;
      for (uint8_t i = 0; i < length; ++i) response[i] = frame.data[i + 1];
      responseLength = length;
      lastResponseCanId_ = frame.id;
      hasLastResponseCanId_ = true;
      return true;
    }
    if (pciType != 1) continue;

    const uint16_t totalLength = static_cast<uint16_t>(
        ((frame.data[0] & 0x0FU) << 8U) | frame.data[1]);
    if (totalLength <= 7 || totalLength > responseCapacity ||
        totalLength > kMaxPayload) return false;
    const uint32_t responseId = frame.id;
    if (!sendFlowControl(responseId)) return false;
    uint16_t copied = 0;
    for (uint8_t i = 2; i < 8 && copied < totalLength; ++i)
      response[copied++] = frame.data[i];
    uint8_t expectedSeq = 1;
    while (copied < totalLength) {
      if (!waitFrame(frame, started, timeoutMs)) return false;
      if (!validResponseId(frame) || frame.id != responseId) continue;
      if ((frame.data[0] >> 4U) != 2U ||
          (frame.data[0] & 0x0FU) != expectedSeq) return false;
      expectedSeq = static_cast<uint8_t>((expectedSeq + 1U) & 0x0FU);
      for (uint8_t i = 1; i < 8 && copied < totalLength; ++i)
        response[copied++] = frame.data[i];
    }
    responseLength = static_cast<uint8_t>(totalLength);
    lastResponseCanId_ = responseId;
    hasLastResponseCanId_ = true;
    return true;
  }
  return false;
}

}  // namespace openobd2
