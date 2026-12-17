// Copyright 2018, Bosch Software Innovations GmbH.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "rosbag2_storage_sqlite3/sqlite_wrapper.hpp"

#include <algorithm>
#include <cctype>
#include <iostream>
#include <memory>
#include <regex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "rcutils/types.h"
#include "rosbag2_storage/serialized_bag_message.hpp"

#include "rosbag2_storage_sqlite3/sqlite_exception.hpp"
#include "rosbag2_storage_sqlite3/sqlite_pragmas.hpp"

#include "logging.hpp"

namespace rosbag2_storage_plugins
{

namespace sqlite3_application_functions
{
void sqlite_regexp(sqlite3_context * context, int argc, sqlite3_value ** values)
{
  const char * regex = reinterpret_cast<const char *>(sqlite3_value_text(values[0]));
  const char * text = reinterpret_cast<const char *>(sqlite3_value_text(values[1]));

  if (argc != 2 || regex == nullptr || text == nullptr) {
    sqlite3_result_error(context, "Invalid arguments when calling regexp() function.\n", -1);
    return;
  }

  std::regex input_regex(std::string(regex), std::regex::extended | std::regex::nosubs);

  std::smatch re_match;

  std::string s_text{text};

  bool ret = std::regex_match(s_text, re_match, input_regex);
  sqlite3_result_int(context, ret);
}

}   // namespace sqlite3_application_functions

SqliteWrapper::SqliteWrapper(
  const std::string & uri,
  rosbag2_storage::storage_interfaces::IOFlag io_flag,
  std::unordered_map<std::string, std::string> && pragmas)
: db_ptr(nullptr)
{
  if (io_flag == rosbag2_storage::storage_interfaces::IOFlag::READ_ONLY) {
    int rc = sqlite3_open_v2(
      uri.c_str(), &db_ptr,
      SQLITE_OPEN_READONLY | SQLITE_OPEN_NOMUTEX, nullptr);
    if (rc != SQLITE_OK) {
      std::stringstream errmsg;
      errmsg << "Could not read-only open database. SQLite error (" <<
        rc << "): " << sqlite3_errstr(rc);
      throw SqliteException{errmsg.str()};
    }
  } else {
    int rc = sqlite3_open_v2(
      uri.c_str(), &db_ptr,
      SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_NOMUTEX, nullptr);
    if (rc != SQLITE_OK) {
      std::stringstream errmsg;
      errmsg << "Could not read-write open database. SQLite error (" <<
        rc << "): " << sqlite3_errstr(rc);
      throw SqliteException{errmsg.str()};
    }
  }
  try {
    apply_pragma_settings(pragmas, io_flag);
    sqlite3_extended_result_codes(db_ptr, 1);
    initialize_application_functions();
  } catch (...) {
    const int rc = sqlite3_close(db_ptr);
    if (rc != SQLITE_OK) {
      ROSBAG2_STORAGE_DEFAULT_PLUGINS_LOG_ERROR_STREAM(
        "Could not close open database. Error code: " << rc <<
          " Error message: " << sqlite3_errstr(rc));
    }
    throw;
  }
}

SqliteWrapper::SqliteWrapper()
: db_ptr(nullptr) {}

SqliteWrapper::~SqliteWrapper()
{
  const int rc = sqlite3_close(db_ptr);
  if (rc != SQLITE_OK) {
    ROSBAG2_STORAGE_DEFAULT_PLUGINS_LOG_ERROR_STREAM(
      "Could not close open database. Error code: " << rc <<
        " Error message: " << sqlite3_errstr(rc));
  }
}

void SqliteWrapper::apply_pragma_settings(
  std::unordered_map<std::string, std::string> & pragmas,
  rosbag2_storage::storage_interfaces::IOFlag io_flag)
{
  // Add default pragmas if not overridden by user setting
  {
    auto default_pragmas = SqlitePragmas::default_pragmas();
    if (io_flag == rosbag2_storage::storage_interfaces::IOFlag::READ_WRITE) {
      const auto write_default_pragmas = SqlitePragmas::optimized_writing_pragmas();
      default_pragmas.insert(write_default_pragmas.begin(), write_default_pragmas.end());
    }
    for (const auto & kv : default_pragmas) {
      auto key = kv.first;
      auto default_full_statement = kv.second;
      // insert default if other value not specified for the same key
      if (pragmas.find(key) == pragmas.end()) {
        pragmas.insert(std::make_pair(key, default_full_statement));
      }
    }
  }

  // SQLite ignores pragmas it doesn't know, so check the names first. If this SQLite build
  // can't list its pragmas, the check below that reads each pragma back still catches them.
  std::unordered_set<std::string> known_pragmas;
  for (const auto & row : prepare_statement("PRAGMA pragma_list;")->execute_query<std::string>()) {
    known_pragmas.insert(std::get<0>(row));
  }

  for (auto & kv : pragmas) {
    // Apply the setting. Note that statements that assign value do not reliably return value
    auto pragma_name = kv.first;
    auto pragma_statement = kv.second;
    std::string lowercase_name = pragma_name;
    std::transform(
      lowercase_name.begin(), lowercase_name.end(), lowercase_name.begin(),
      [](unsigned char c) {return static_cast<char>(std::tolower(c));});
    if (!known_pragmas.empty() && known_pragmas.count(lowercase_name) == 0) {
      throw SqliteException{"Unknown SQLite pragma '" + pragma_name + "' in '" +
              pragma_statement + "'. See https://www.sqlite.org/pragma.html for the pragma names."};
    }
    prepare_statement(pragma_statement)->execute_and_reset();

    // Check if the value is set, reading the pragma
    auto statement_for_check = "PRAGMA " + pragma_name + ";";
    prepare_statement(statement_for_check)->execute_and_reset(true);
  }
}

std::string SqliteWrapper::query_pragma_value(const std::string & key)
{
  auto query = "PRAGMA " + key + ";";
  auto pragma_value = prepare_statement(query)->execute_query<std::string>().get_single_line();
  return std::get<0>(pragma_value);
}

bool SqliteWrapper::table_exists(const std::string & table_name)
{
  auto query = "SELECT count(*) FROM sqlite_master WHERE type='table' AND name=?;";
  auto query_result = prepare_statement(query)->bind(table_name)->execute_query<int>();
  return std::get<0>(*query_result.begin());
}

bool SqliteWrapper::field_exists(const std::string & table_name, const std::string & field_name)
{
  auto query = "SELECT INSTR(sql, ?) FROM sqlite_master WHERE type='table' AND name=?;";
  auto query_result = prepare_statement(query)->bind(field_name, table_name)->execute_query<int>();
  auto query_result_begin = query_result.begin();
  if (query_result_begin == query_result.end()) {
    std::stringstream errmsg;
    errmsg << "field_exists(..) failed. Table `" << table_name << "` doesn't exist!";
    throw SqliteException{errmsg.str()};
  }
  auto position = *(query_result_begin);
  return std::get<0>(position);
}

SqliteStatement SqliteWrapper::prepare_statement(const std::string & query)
{
  return std::make_shared<SqliteStatementWrapper>(db_ptr, query);
}

int64_t SqliteWrapper::get_last_insert_id()
{
  return sqlite3_last_insert_rowid(db_ptr);
}

SqliteWrapper::operator bool()
{
  return db_ptr != nullptr;
}

sqlite3 * SqliteWrapper::get_database()
{
  return db_ptr;
}

void SqliteWrapper::initialize_application_functions()
{
  sqlite3_create_function(
    db_ptr, "regexp", 2, SQLITE_ANY, nullptr,
    &sqlite3_application_functions::sqlite_regexp, nullptr, nullptr);
}

}  // namespace rosbag2_storage_plugins
