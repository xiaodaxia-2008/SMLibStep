// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <smlib_step/smlib_step.h>

#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace smlib_step::p21
{

enum class ValueKind
{
    None,     // $
    Derived,  // *
    Num,      // integer or real
    Str,      // '...'
    Ref,      // #123
    Enum,     // .NAME.
    List,     // (a, b, ...)
    Typed     // KEYWORD(a, b, ...)
};

struct Value
{
    ValueKind kind = ValueKind::None;
    double num = 0.0;
    int64_t ref = 0;
    std::string text;
    std::vector<Value> list;

    static Value MakeNone() { return {}; }
    static Value MakeDerived()
    {
        Value v;
        v.kind = ValueKind::Derived;
        return v;
    }
    static Value MakeNum(double d)
    {
        Value v;
        v.kind = ValueKind::Num;
        v.num = d;
        return v;
    }
    static Value MakeStr(std::string s)
    {
        Value v;
        v.kind = ValueKind::Str;
        v.text = std::move(s);
        return v;
    }
    static Value MakeRef(int64_t id)
    {
        Value v;
        v.kind = ValueKind::Ref;
        v.ref = id;
        return v;
    }
    static Value MakeEnum(std::string e)
    {
        Value v;
        v.kind = ValueKind::Enum;
        v.text = std::move(e);
        return v;
    }
    static Value MakeList(std::vector<Value> items)
    {
        Value v;
        v.kind = ValueKind::List;
        v.list = std::move(items);
        return v;
    }
    static Value MakeTyped(std::string type, std::vector<Value> params)
    {
        Value v;
        v.kind = ValueKind::Typed;
        v.text = std::move(type);
        v.list = std::move(params);
        return v;
    }

    bool IsNone() const { return kind == ValueKind::None; }
    bool IsNum() const { return kind == ValueKind::Num; }
    bool IsStr() const { return kind == ValueKind::Str; }
    bool IsRef() const { return kind == ValueKind::Ref; }
    bool IsEnum() const { return kind == ValueKind::Enum; }
    bool IsList() const { return kind == ValueKind::List; }
    bool IsTyped() const { return kind == ValueKind::Typed; }
};

struct EntityRecord
{
    std::string type;
    std::vector<Value> params;
};

struct Entity
{
    int64_t id = 0;
    std::vector<EntityRecord> records; // 1 for simple, >1 for complex entity

    const EntityRecord* FindRecord(const std::string& type) const;
    bool HasRecord(const std::string& type) const { return FindRecord(type) != nullptr; }
    std::string PrimaryType() const { return records.empty() ? std::string{} : records[0].type; }
};

struct HeaderInfo
{
    std::string description;
    std::string name;
    std::string timestamp;
    std::string schema;
};

struct Units
{
    double length_to_mm = 1.0;       // multiplier to convert file length unit to millimeters
    double angle_to_rad = 1.0;       // multiplier to convert file plane angle unit to radians
    std::string length_name = "mm";
    std::string angle_name = "rad";
};

struct Model
{
    HeaderInfo header;
    Units units;
    std::unordered_map<int64_t, Entity> entities;
    std::vector<int64_t> entity_order;
    std::vector<int64_t> dropped;

    const Entity* Find(int64_t id) const;
    const Entity* Resolve(const Value& v) const;
};

SMLIB_STEP_API Model Parse(std::string_view content, std::string* error = nullptr);

// Convenience accessors
bool GetDouble(const std::vector<Value>& params, size_t idx, double& out);
bool GetInt(const std::vector<Value>& params, size_t idx, int64_t& out);
bool GetRef(const std::vector<Value>& params, size_t idx, int64_t& out);
bool GetBool(const std::vector<Value>& params, size_t idx, bool& out);
const std::string* GetStr(const std::vector<Value>& params, size_t idx);
const std::vector<Value>* GetList(const std::vector<Value>& params, size_t idx);

} // namespace smlib_step::p21
