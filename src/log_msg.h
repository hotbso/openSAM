//
//    Copyright (C) 2023, 2025 Holger Teutsch
//
//    This library is free software; you can redistribute it and/or
//    modify it under the terms of the GNU Lesser General Public
//    License as published by the Free Software Foundation; either
//    version 2.1 of the License, or (at your option) any later version.
//
//    This library is distributed in the hope that it will be useful,
//    but WITHOUT ANY WARRANTY; without even the implied warranty of
//    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//    Lesser General Public License for more details.
//
//    You should have received a copy of the GNU Lesser General Public
//    License along with this library; if not, write to the Free Software
//    Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301
//    USA
//

#pragma once

#include <string>
#include <format>

// define this in your plugin, e.g.
// const char* log_msg_prefix = "opensam: ";
// bool log_debug = whatever

extern const char* log_msg_prefix;
extern bool log_debug;

// functions
extern void LogMsgImpl(const std::string& line) noexcept;
extern void LogMsgRawImpl(const char*, int, const char *) noexcept;
extern void LogMsgRawImpl(const char*, int, const std::string& str) noexcept;

// This macro is used to log messages with a file name and line number.
#ifdef __FILE_NAME__
#define LogMsg(fmt, ...) LogMsgImpl(std::format(__FILE_NAME__ ":{}: " fmt "\n", __LINE__ __VA_OPT__(,) __VA_ARGS__))
#define LogMsgRaw(str) LogMsgRawImpl(__FILE_NAME__, __LINE__, str)
#else
#define LogMsg(fmt, ...) LogMsgImpl(std::format(__FILE__ ":{}: " fmt "\n", __LINE__ __VA_OPT__(,) __VA_ARGS__))
#define LogMsgRaw(str) LogMsgRawImpl(__FILE__, __LINE__, str)
#endif

// test log_debug before expensive formatting is done
#define LogMsgDebug(fmt, ...) do { if (log_debug) LogMsg(fmt, __VA_ARGS__); } while (0)
#define LogMsgRawDebug(str) do { if (log_debug) LogMsgRaw(str); } while (0)

// set logging for a code block or call hierarchy with RAII
class PushLogDebug {
    bool log_debug_prev_;

   public:
    PushLogDebug(bool new_value) : log_debug_prev_(log_debug) { log_debug = new_value; }
    ~PushLogDebug() { log_debug = log_debug_prev_; }
};
