// SPDX-License-Identifier: Apache-2.0
#include "step_p21_internal.h"

#include <algorithm>
#include <cctype>

namespace smlib_step::p21
{

std::string ToUpperAscii(std::string_view s)
{
    std::string out(s);
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return out;
}

std::vector<Token> Tokenize(std::string_view src)
{
    std::vector<Token> toks;
    toks.reserve(src.size() / 8 + 16);

    const size_t n = src.size();
    size_t i = 0;
    while (i < n)
    {
        const unsigned char ch = static_cast<unsigned char>(src[i]);
        if (std::isspace(ch))
        {
            ++i;
            continue;
        }
        // Block comment /* ... */
        if (ch == '/' && i + 1 < n && src[i + 1] == '*')
        {
            i += 2;
            while (i + 1 < n && !(src[i] == '*' && src[i + 1] == '/'))
                ++i;
            i = (i + 1 < n) ? i + 2 : n;
            continue;
        }
        switch (ch)
        {
        case '(': toks.push_back({TokKind::LParen, "("}); ++i; continue;
        case ')': toks.push_back({TokKind::RParen, ")"}); ++i; continue;
        case ',': toks.push_back({TokKind::Comma, ","}); ++i; continue;
        case ';': toks.push_back({TokKind::Semi, ";"}); ++i; continue;
        case '=': toks.push_back({TokKind::Eq, "="}); ++i; continue;
        case '$': toks.push_back({TokKind::Dollar, "$"}); ++i; continue;
        case '*': toks.push_back({TokKind::Star, "*"}); ++i; continue;
        default: break;
        }
        // Entity reference #123
        if (ch == '#')
        {
            ++i;
            const size_t start = i;
            while (i < n && std::isdigit(static_cast<unsigned char>(src[i])))
                ++i;
            toks.push_back({TokKind::Ref, std::string(src.substr(start, i - start))});
            continue;
        }
        // String '...' with '' escape
        if (ch == '\'')
        {
            ++i;
            std::string s;
            while (i < n)
            {
                if (src[i] == '\'')
                {
                    if (i + 1 < n && src[i + 1] == '\'')
                    {
                        s.push_back('\'');
                        i += 2;
                        continue;
                    }
                    ++i;
                    break;
                }
                s.push_back(src[i++]);
            }
            toks.push_back({TokKind::Str, std::move(s)});
            continue;
        }
        // Enumeration .NAME.
        if (ch == '.')
        {
            ++i;
            const size_t start = i;
            while (i < n && src[i] != '.')
                ++i;
            std::string e = ToUpperAscii(src.substr(start, i - start));
            if (i < n && src[i] == '.')
                ++i;
            toks.push_back({TokKind::Enum, std::move(e)});
            continue;
        }
        // Number: [+-]? digits ('.' digits?)? ([eE] [+-]? digits)?
        if (std::isdigit(ch) || ch == '+' || ch == '-')
        {
            const size_t start = i;
            if (src[i] == '+' || src[i] == '-')
                ++i;
            while (i < n && std::isdigit(static_cast<unsigned char>(src[i])))
                ++i;
            if (i < n && src[i] == '.')
            {
                ++i;
                while (i < n && std::isdigit(static_cast<unsigned char>(src[i])))
                    ++i;
            }
            if (i < n && (src[i] == 'e' || src[i] == 'E'))
            {
                ++i;
                if (i < n && (src[i] == '+' || src[i] == '-'))
                    ++i;
                while (i < n && std::isdigit(static_cast<unsigned char>(src[i])))
                    ++i;
            }
            toks.push_back({TokKind::Num, std::string(src.substr(start, i - start))});
            continue;
        }
        // Keyword / identifier
        if (std::isalpha(ch) || ch == '_')
        {
            const size_t start = i;
            while (i < n)
            {
                const unsigned char c = static_cast<unsigned char>(src[i]);
                if (std::isalnum(c) || c == '_')
                    ++i;
                else
                    break;
            }
            toks.push_back({TokKind::Kw, ToUpperAscii(src.substr(start, i - start))});
            continue;
        }
        // Skip unknown byte
        ++i;
    }
    toks.push_back({TokKind::Eof, {}});
    return toks;
}

} // namespace smlib_step::p21
