// SPDX-License-Identifier: Apache-2.0
#include "step_p21_internal.h"

#include <cstdlib>
#include <exception>

namespace smlib_step::p21
{

namespace
{

const Token& Expect(const std::vector<Token>& toks, size_t& pos, TokKind k)
{
    const Token& t = toks[pos];
    if (t.kind != k)
        throw 1;
    ++pos;
    return t;
}

void SkipBalancedParens(const std::vector<Token>& toks, size_t& pos)
{
    if (toks[pos].kind != TokKind::LParen)
        return;
    int depth = 0;
    while (toks[pos].kind != TokKind::Eof)
    {
        if (toks[pos].kind == TokKind::LParen)
            ++depth;
        else if (toks[pos].kind == TokKind::RParen)
        {
            --depth;
            if (depth == 0)
            {
                ++pos;
                return;
            }
        }
        ++pos;
    }
}

Value ParseValue(const std::vector<Token>& toks, size_t& pos, bool lenient)
{
    const Token& t = toks[pos];
    switch (t.kind)
    {
    case TokKind::Str:
        ++pos;
        return Value::MakeStr(t.text);
    case TokKind::Ref:
        ++pos;
        return Value::MakeRef(std::stoll(t.text));
    case TokKind::Num:
        ++pos;
        return Value::MakeNum(std::strtod(t.text.c_str(), nullptr));
    case TokKind::Enum:
        ++pos;
        return Value::MakeEnum(t.text);
    case TokKind::Dollar:
        ++pos;
        return Value::MakeNone();
    case TokKind::Star:
        ++pos;
        return Value::MakeDerived();
    case TokKind::LParen:
    {
        ++pos;
        auto items = ParseParamList(toks, pos, lenient);
        Expect(toks, pos, TokKind::RParen);
        return Value::MakeList(std::move(items));
    }
    case TokKind::Kw:
    {
        std::string type = t.text;
        ++pos;
        Expect(toks, pos, TokKind::LParen);
        auto params = ParseParamList(toks, pos, lenient);
        Expect(toks, pos, TokKind::RParen);
        return Value::MakeTyped(std::move(type), std::move(params));
    }
    default:
        throw 1;
    }
}

EntityRecord ParseRecord(const std::vector<Token>& toks, size_t& pos, bool lenient)
{
    EntityRecord rec;
    rec.type = Expect(toks, pos, TokKind::Kw).text;
    Expect(toks, pos, TokKind::LParen);
    rec.params = ParseParamList(toks, pos, lenient);
    Expect(toks, pos, TokKind::RParen);
    return rec;
}

Entity ParseInstance(const std::vector<Token>& toks, size_t& pos, int64_t id, bool lenient)
{
    Entity ent;
    ent.id = id;
    if (toks[pos].kind == TokKind::LParen)
    {
        // Complex entity: ( TYPE1(...) TYPE2(...) ... );
        ++pos;
        while (toks[pos].kind != TokKind::RParen && toks[pos].kind != TokKind::Eof)
            ent.records.push_back(ParseRecord(toks, pos, lenient));
        Expect(toks, pos, TokKind::RParen);
    }
    else
    {
        ent.records.push_back(ParseRecord(toks, pos, lenient));
    }
    if (toks[pos].kind == TokKind::Semi)
        ++pos;
    return ent;
}

} // namespace

std::vector<Value> ParseParamList(const std::vector<Token>& toks, size_t& pos, bool lenient)
{
    std::vector<Value> params;
    if (toks[pos].kind == TokKind::RParen)
        return params;
    for (;;)
    {
        const TokKind k = toks[pos].kind;
        if (lenient && (k == TokKind::Comma || k == TokKind::RParen))
            params.push_back(Value::MakeNone());
        else
            params.push_back(ParseValue(toks, pos, lenient));

        if (toks[pos].kind == TokKind::Comma)
        {
            ++pos;
            continue;
        }
        break;
    }
    return params;
}

Model Parse(std::string_view content, std::string* error)
{
    try
    {
        const auto toks = Tokenize(content);
        size_t pos = 0;
        Model model;

        while (toks[pos].kind != TokKind::Eof)
        {
            if (toks[pos].kind == TokKind::Kw && toks[pos].text == "HEADER")
            {
                ++pos;
                if (toks[pos].kind == TokKind::Semi)
                    ++pos;
                ParseHeaderSection(toks, pos, model.header);
                continue;
            }
            if (toks[pos].kind == TokKind::Kw && toks[pos].text == "DATA")
            {
                ++pos;
                if (toks[pos].kind == TokKind::LParen)
                    SkipBalancedParens(toks, pos);
                if (toks[pos].kind == TokKind::Semi)
                    ++pos;
                continue;
            }
            if (toks[pos].kind != TokKind::Ref)
            {
                ++pos;
                continue;
            }
            const int64_t id = std::stoll(Expect(toks, pos, TokKind::Ref).text);
            if (toks[pos].kind != TokKind::Eq)
                continue;
            ++pos;

            const size_t start = pos;
            try
            {
                Entity ent = ParseInstance(toks, pos, id, false);
                if (model.entities.find(id) == model.entities.end())
                    model.entity_order.push_back(id);
                model.entities.insert_or_assign(id, std::move(ent));
                continue;
            }
            catch (...)
            {
            }

            pos = start;
            try
            {
                Entity ent = ParseInstance(toks, pos, id, true);
                if (model.entities.find(id) == model.entities.end())
                    model.entity_order.push_back(id);
                model.entities.insert_or_assign(id, std::move(ent));
                continue;
            }
            catch (...)
            {
                while (toks[pos].kind != TokKind::Semi && toks[pos].kind != TokKind::Eof)
                    ++pos;
                if (toks[pos].kind == TokKind::Semi)
                    ++pos;
                model.dropped.push_back(id);
            }
        }

        ExtractUnits(model);
        return model;
    }
    catch (const std::exception& ex)
    {
        if (error)
            *error = ex.what();
        return {};
    }
    catch (...)
    {
        if (error)
            *error = "Unknown STEP parse error";
        return {};
    }
}

} // namespace smlib_step::p21
