// SPDX-License-Identifier: Apache-2.0
#include "step_p21_internal.h"

namespace smlib_step::p21
{

void ParseHeaderSection(const std::vector<Token>& toks, size_t& pos, HeaderInfo& hdr)
{
    auto peek = [&]() -> const Token& { return toks[pos]; };

    while (peek().kind != TokKind::Eof)
    {
        if (peek().kind == TokKind::Kw && peek().text == "ENDSEC")
        {
            ++pos;
            if (peek().kind == TokKind::Semi)
                ++pos;
            return;
        }
        if (peek().kind == TokKind::Kw && peek().text == "FILE_DESCRIPTION")
        {
            ++pos;
            if (peek().kind == TokKind::LParen)
            {
                ++pos;
                auto params = ParseParamList(toks, pos, true);
                if (peek().kind == TokKind::RParen)
                    ++pos;
                if (!params.empty() && params[0].IsList() && !params[0].list.empty() &&
                    params[0].list[0].IsStr())
                    hdr.description = params[0].list[0].text;
            }
            if (peek().kind == TokKind::Semi)
                ++pos;
            continue;
        }
        if (peek().kind == TokKind::Kw && peek().text == "FILE_NAME")
        {
            ++pos;
            if (peek().kind == TokKind::LParen)
            {
                ++pos;
                auto params = ParseParamList(toks, pos, true);
                if (peek().kind == TokKind::RParen)
                    ++pos;
                if (params.size() > 0 && params[0].IsStr())
                    hdr.name = params[0].text;
                if (params.size() > 1 && params[1].IsStr())
                    hdr.timestamp = params[1].text;
            }
            if (peek().kind == TokKind::Semi)
                ++pos;
            continue;
        }
        if (peek().kind == TokKind::Kw && peek().text == "FILE_SCHEMA")
        {
            ++pos;
            if (peek().kind == TokKind::LParen)
            {
                ++pos;
                auto params = ParseParamList(toks, pos, true);
                if (peek().kind == TokKind::RParen)
                    ++pos;
                if (!params.empty() && params[0].IsList() && !params[0].list.empty() &&
                    params[0].list[0].IsStr())
                    hdr.schema = params[0].list[0].text;
            }
            if (peek().kind == TokKind::Semi)
                ++pos;
            continue;
        }
        ++pos;
    }
}

} // namespace smlib_step::p21
