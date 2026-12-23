#pragma once
// SPDX-License-Identifier: MIT
// FireWatch — webhook body {{placeholder}} substitution (DESIGN.md §6.2).
// Pure std::string, Arduino-free: unit-tested on the host (env:native).
//
// Semantics (kept identical to the v1 Arduino String implementation):
//   - every occurrence of {{name}} is replaced,
//   - scanning continues past a replacement (a value containing the token
//     name is not re-expanded),
//   - unknown tokens are left untouched in the output.

#include <string>
#include <utility>
#include <vector>

namespace fw {

using TemplateTokens = std::vector<std::pair<std::string, std::string>>;

inline std::string renderTemplate(const std::string& tpl, const TemplateTokens& tokens) {
  std::string out = tpl;
  for (const auto& kv : tokens) {
    const std::string token = "{{" + kv.first + "}}";
    size_t pos = 0;
    while ((pos = out.find(token, pos)) != std::string::npos) {
      out.replace(pos, token.length(), kv.second);
      pos += kv.second.length(); // continue past the replacement
    }
  }
  return out;
}

} // namespace fw