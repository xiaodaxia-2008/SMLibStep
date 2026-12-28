// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "step_p21.h"

#include <string>
#include <string_view>
#include <vector>

namespace smlib_step::p21
{

enum class TokKind
{
    Eof,
    Kw,      // IDENTIFIER
    Ref,     // #digits
    Num,     // number
    Str,     // 'string'
    Enum,    // .ENUM.
    LParen,  // (
    RParen,  // )
    Comma,   // ,
    Semi,    // ;
    Eq,      // =
    Dollar,  // $
    Star     // *
};

struct Token
{
    TokKind kind = TokKind::Eof;
    std::string text;
};

std::string ToUpperAscii(std::string_view s);
std::vector<Token> Tokenize(std::string_view src);

// Header & units extraction helpers implemented in header.cpp / units.cpp
void ParseHeaderSection(const std::vector<Token>& toks, size_t& pos, HeaderInfo& hdr);
void ExtractUnits(Model& model);

// Shared value/param parsing helpers implemented in parser.cpp
std::vector<Value> ParseParamList(const std::vector<Token>& toks, size_t& pos, bool lenient);

} // namespace smlib_step::p21
