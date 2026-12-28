// SPDX-License-Identifier: Apache-2.0
#include "step_p21.h"

#include <cmath>

namespace smlib_step::p21
{

const EntityRecord* Entity::FindRecord(const std::string& type) const
{
    for (const auto& r : records)
    {
        if (r.type == type)
            return &r;
    }
    return nullptr;
}

const Entity* Model::Find(int64_t id) const
{
    const auto it = entities.find(id);
    return it == entities.end() ? nullptr : &it->second;
}

const Entity* Model::Resolve(const Value& v) const
{
    return v.IsRef() ? Find(v.ref) : nullptr;
}

bool GetDouble(const std::vector<Value>& params, size_t idx, double& out)
{
    if (idx >= params.size() || !params[idx].IsNum())
        return false;
    out = params[idx].num;
    return true;
}

bool GetInt(const std::vector<Value>& params, size_t idx, int64_t& out)
{
    if (idx >= params.size() || !params[idx].IsNum())
        return false;
    out = static_cast<int64_t>(std::llround(params[idx].num));
    return true;
}

bool GetRef(const std::vector<Value>& params, size_t idx, int64_t& out)
{
    if (idx >= params.size() || !params[idx].IsRef())
        return false;
    out = params[idx].ref;
    return true;
}

bool GetBool(const std::vector<Value>& params, size_t idx, bool& out)
{
    if (idx >= params.size() || !params[idx].IsEnum())
        return false;
    if (params[idx].text == "T" || params[idx].text == "TRUE")
    {
        out = true;
        return true;
    }
    if (params[idx].text == "F" || params[idx].text == "FALSE")
    {
        out = false;
        return true;
    }
    return false;
}

const std::string* GetStr(const std::vector<Value>& params, size_t idx)
{
    if (idx >= params.size() || !params[idx].IsStr())
        return nullptr;
    return &params[idx].text;
}

const std::vector<Value>* GetList(const std::vector<Value>& params, size_t idx)
{
    if (idx >= params.size() || !params[idx].IsList())
        return nullptr;
    return &params[idx].list;
}

} // namespace smlib_step::p21
