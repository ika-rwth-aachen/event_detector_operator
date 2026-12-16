// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <random>
#include <sstream>
#include <string>

namespace event_detector_operator_plugin {

/**
 * @brief Helpers for the structured log lines for the evaluation (prefix '[EVAL]', followed by one JSON object).
 */
namespace eval_log {

/**
 * @brief Escapes a string for a JSON string value (quotes, backslashes, control characters).
 */
inline std::string jsonEscape(const std::string& value) {
  std::ostringstream escaped;
  for (const char c : value) {
    if (c == '"' || c == '\\') {
      escaped << '\\' << c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      escaped << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(c) << std::dec;
    } else {
      escaped << c;
    }
  }
  return escaped.str();
}

/**
 * @brief Current wall time (system clock) in nanoseconds since the Unix epoch.
 */
inline int64_t wallTimeNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

/**
 * @brief Formats 16 bytes as UUID string ('xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx', lowercase), the format of Python's
 * str(uuid.UUID(bytes=...)) that the Application Manager uses for the goal ID.
 */
inline std::string uuidToString(const std::array<uint8_t, 16>& bytes) {
  std::ostringstream uuid;
  uuid << std::hex << std::setfill('0');
  for (size_t i = 0; i < bytes.size(); ++i) {
    if (i == 4 || i == 6 || i == 8 || i == 10) uuid << '-';
    uuid << std::setw(2) << static_cast<int>(bytes[i]);
  }
  return uuid.str();
}

/**
 * @brief Generates a random UUID (version 4) string, e.g., as ID of a decision.
 */
inline std::string generateUuid() {
  thread_local std::mt19937_64 generator{std::random_device{}()};
  std::array<uint8_t, 16> bytes;
  for (size_t i = 0; i < bytes.size(); i += 8) {
    const uint64_t value = generator();
    for (size_t j = 0; j < 8; ++j) bytes[i + j] = static_cast<uint8_t>(value >> (8 * j));
  }
  bytes[6] = static_cast<uint8_t>((bytes[6] & 0x0F) | 0x40);  // version 4
  bytes[8] = static_cast<uint8_t>((bytes[8] & 0x3F) | 0x80);  // variant RFC 4122
  return uuidToString(bytes);
}

}  // namespace eval_log

}  // namespace event_detector_operator_plugin
