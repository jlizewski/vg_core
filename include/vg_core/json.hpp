#pragma once

// A small JSON reader: enough for the files vg_core reads but didn't write
// itself (GeoJSON from public datasets, site.json). Parses a whole document
// into a tree of values; numbers are doubles.

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace vg {

class JsonValue {
 public:
  enum class Type { Null, Bool, Number, String, Array, Object };

  JsonValue() = default;

  Type type() const { return type_; }
  bool is_null() const { return type_ == Type::Null; }
  bool is_number() const { return type_ == Type::Number; }
  bool is_string() const { return type_ == Type::String; }
  bool is_array() const { return type_ == Type::Array; }
  bool is_object() const { return type_ == Type::Object; }

  // The value as that type. Throw std::runtime_error if it's another type.
  bool as_bool() const;
  double as_number() const;
  const std::string& as_string() const;
  const std::vector<JsonValue>& as_array() const;
  const std::map<std::string, JsonValue>& as_object() const;

  // An object's member, or nullptr if this isn't an object or has no such key.
  const JsonValue* find(const std::string& key) const;
  // A member's number or string, or the fallback if it's missing, null or
  // another type.
  double number_or(const std::string& key, double fallback) const;
  std::string string_or(const std::string& key, const std::string& fallback) const;

  // Throws std::runtime_error, with the offset, if text isn't valid JSON.
  static JsonValue parse(const std::string& text);

 private:
  friend class JsonParser;
  Type type_ = Type::Null;
  bool bool_ = false;
  double number_ = 0.0;
  std::string string_;
  std::shared_ptr<std::vector<JsonValue>> array_;
  std::shared_ptr<std::map<std::string, JsonValue>> object_;
};

// A string as a JSON string literal, quoted and escaped.
std::string json_quote(const std::string& text);

}  // namespace vg
