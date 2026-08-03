#ifndef JSON_JSON_H_STUB
#define JSON_JSON_H_STUB

#include_next <json/json.h>

#if 0

#include <string>
#include <map>
#include <vector>
#include <memory>

namespace Json {

using Int64 = long long;
using UInt64 = unsigned long long;

enum ValueType {
    nullValue = 0,
    intValue,
    uintValue,
    realValue,
    stringValue,
    booleanValue,
    arrayValue,
    objectValue
};

class Value {
public:
    Value() = default;
    Value(ValueType type) : type_(type) {}
    Value(const std::string& str) : string_value_(str), is_string_(true) {}
    Value(int val) : int_value_(val), is_int_(true) {}
    Value(unsigned int val) : int_value_(static_cast<int>(val)), is_int_(true) {}
    Value(long val) : int_value_(static_cast<int>(val)), is_int_(true) {}
    Value(unsigned long val) : int_value_(static_cast<int>(val)), is_int_(true) {}
    Value(long long val) : int_value_(static_cast<int>(val)), is_int_(true) {}
    Value(unsigned long long val) : int_value_(static_cast<int>(val)), is_int_(true) {}
    Value(double val) : double_value_(val), is_double_(true) {}
    Value(bool val) : bool_value_(val), is_bool_(true) {}

    Value& operator[](const std::string& key) {
        return members_[key];
    }

    Value& operator[](const char* key) {
        return members_[std::string(key)];
    }

    const Value& operator[](const std::string& key) const {
        static Value empty;
        auto it = members_.find(key);
        return it != members_.end() ? it->second : empty;
    }

    Value& operator[](int index) {
        if (index >= static_cast<int>(array_.size())) {
            array_.resize(index + 1);
        }
        return array_[index];
    }

    const Value& operator[](int index) const {
        static Value empty;
        return index < static_cast<int>(array_.size()) ? array_[index] : empty;
    }

    Value& append(const Value& val) {
        array_.push_back(val);
        return array_.back();
    }

    std::string asString() const { return string_value_; }
    int asInt() const { return int_value_; }
    unsigned int asUInt() const { return static_cast<unsigned int>(int_value_); }
    Int64 asInt64() const { return static_cast<Int64>(int_value_); }
    UInt64 asUInt64() const { return static_cast<UInt64>(int_value_); }
    double asDouble() const { return double_value_; }
    bool asBool() const { return bool_value_; }

    Value get(const std::string& key, const Value& defaultValue) const {
        auto it = members_.find(key);
        return it != members_.end() ? it->second : defaultValue;
    }

    Value get(const char* key, const Value& defaultValue) const {
        return get(std::string(key), defaultValue);
    }

    bool isMember(const std::string& key) const {
        return members_.find(key) != members_.end();
    }

    bool isNull() const { return !is_string_ && !is_int_ && !is_double_ && !is_bool_ && members_.empty() && array_.empty(); }
    bool isString() const { return is_string_; }
    bool isInt() const { return is_int_; }
    bool isDouble() const { return is_double_; }
    bool isBool() const { return is_bool_; }
    bool isArray() const { return !array_.empty(); }
    bool isObject() const { return !members_.empty(); }

    size_t size() const { return array_.empty() ? members_.size() : array_.size(); }

    std::vector<std::string> getMemberNames() const {
        std::vector<std::string> names;
        for (const auto& pair : members_) {
            names.push_back(pair.first);
        }
        return names;
    }

    using ArrayIterator = std::vector<Value>::iterator;
    using ConstArrayIterator = std::vector<Value>::const_iterator;

    ArrayIterator begin() { return array_.begin(); }
    ArrayIterator end() { return array_.end(); }
    ConstArrayIterator begin() const { return array_.begin(); }
    ConstArrayIterator end() const { return array_.end(); }

    void clear() {
        members_.clear();
        array_.clear();
        string_value_.clear();
        int_value_ = 0;
        double_value_ = 0.0;
        bool_value_ = false;
        is_string_ = is_int_ = is_double_ = is_bool_ = false;
    }

private:
    std::map<std::string, Value> members_;
    std::vector<Value> array_;
    std::string string_value_;
    int int_value_ = 0;
    double double_value_ = 0.0;
    bool bool_value_ = false;
    bool is_string_ = false;
    bool is_int_ = false;
    bool is_double_ = false;
    bool is_bool_ = false;
    ValueType type_ = nullValue;
};

class Reader {
public:
    bool parse(const std::string& document, Value& root, bool) {
        (void)document;
        (void)root;
        return false;
    }

    std::string getFormattedErrorMessages() const {
        return "JSON parsing not implemented in stub";
    }
};

class StreamWriterBuilder {
public:
    Value& operator[](const std::string& key) {
        return settings_[key];
    }

    std::unique_ptr<class StreamWriter> newStreamWriter() const;

private:
    Value settings_;
};

class StreamWriter {
public:
    virtual ~StreamWriter() = default;
    virtual int write(const Value& root, std::ostream* sout) = 0;
};

inline std::unique_ptr<StreamWriter> StreamWriterBuilder::newStreamWriter() const {
    return nullptr;
}

inline std::string writeString(const StreamWriterBuilder&, const Value&) {
    return "{}";
}

class CharReaderBuilder {
public:
    CharReaderBuilder() = default;
};

inline bool parseFromStream(const CharReaderBuilder&, std::istream& stream, Value* root, std::string* errors) {
    (void)stream;
    if (root) {
        root->clear();
    }
    if (errors) {
        *errors = "";
    }
    return true;
}

inline std::ostream& operator<<(std::ostream& os, const Value& value) {
    if (value.isString()) {
        os << "\"" << value.asString() << "\"";
    } else if (value.isInt()) {
        os << value.asInt();
    } else if (value.isDouble()) {
        os << value.asDouble();
    } else if (value.isBool()) {
        os << (value.asBool() ? "true" : "false");
    } else {
        os << "{}";
    }
    return os;
}

inline std::istream& operator>>(std::istream& is, Value& value) {
    value.clear();
    return is;
}

} // namespace Json

#endif

#endif // JSON_JSON_H_STUB
