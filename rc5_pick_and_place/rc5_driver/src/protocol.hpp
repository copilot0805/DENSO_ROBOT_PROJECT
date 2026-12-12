// protocol.hpp - giao thuc PC <-> RC5 (khong phu thuoc ROS, test duoc doc lap)
#pragma once
#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <vector>

namespace rc5 {

using Joints = std::array<double, 6>;

// PC -> RC5: "j1,j2,j3,j4,j5,j6#LEN" + eol, j = round(deg*100), LEN = do dai chuoi truoc '#'.
// Luon du 6 field (ne bug treo I1 cua TASK12) va luon co "#LEN"
// (khong bao gio roi vao nhanh "0,0,0,0,0,0" tran -> TASK12 dua ca 6 truc ve 0).
inline std::string build_frame(const Joints& deg, const std::string& eol) {
  std::string body;
  for (size_t i = 0; i < 6; ++i) {
    if (i) body += ',';
    double x = deg[i] * 100.0;
    long v = std::lround(x);
    // khong lam tron ra xa 0 (vd 168.999 -> 169.00 co the vuot software limit)
    if (std::fabs(static_cast<double>(v)) > std::fabs(x) + 1e-6) v += (v > 0) ? -1 : 1;
    body += std::to_string(v);
  }
  return body + "#" + std::to_string(body.size()) + eol;
}

// RC5 -> PC (CURJNT): chiu duoc "(1.5, -2, ...)", "1.5,-2,...", khoang trang, so dang E.
// Tra ve tat ca so trong dong; dong co token khong phai so -> nullopt.
inline std::optional<std::vector<double>> parse_numbers(const std::string& line) {
  std::string s;
  for (char c : line) {
    unsigned char u = static_cast<unsigned char>(c);
    if (std::isdigit(u) || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E' || c == ',')
      s += c;
    // bo ngoac, khoang trang, ky tu khac
  }
  if (s.empty()) return std::nullopt;
  std::vector<double> out;
  size_t start = 0;
  while (true) {
    size_t comma = s.find(',', start);
    std::string tok = s.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
    if (tok.empty()) return std::nullopt;
    char* end = nullptr;
    errno = 0;
    double v = std::strtod(tok.c_str(), &end);
    if (errno != 0 || end == tok.c_str() || *end != '\0' || !std::isfinite(v)) return std::nullopt;
    out.push_back(v);
    if (comma == std::string::npos) break;
    start = comma + 1;
  }
  return out;
}

inline double max_abs_diff(const Joints& a, const Joints& b) {
  double m = 0.0;
  for (size_t i = 0; i < 6; ++i) m = std::max(m, std::fabs(a[i] - b[i]));
  return m;
}

// Hien thi \r \n cho log
inline std::string escape(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '\r') o += "\\r";
    else if (c == '\n') o += "\\n";
    else if (std::isprint(static_cast<unsigned char>(c))) o += c;
    else { char b[8]; std::snprintf(b, sizeof b, "\\x%02X", static_cast<unsigned char>(c)); o += b; }
  }
  return o;
}

}  // namespace rc5

