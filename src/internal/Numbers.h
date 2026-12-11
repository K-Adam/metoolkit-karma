#pragma once

#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>
#include <type_traits>
#ifdef __APPLE__
#include <limits>
#include <xlocale.h>
#endif

// Karma files always use '.' for decimals, so number text must not follow the host's C locale.

// strtod semantics: leading space and a '+' are skipped, and *end == s means nothing was read. Unlike strtol,
// an out of range value or a '-' on an unsigned type is not read either.
template <class T>
T parseNumber(const char* s, char** end)
{
    const char* p = s + std::strspn(s, " \t\r\n");
    if (*p == '+' && p[1] != '-')
        ++p;
    T v{};
    const char* e;
#if defined(__ANDROID__) || defined(__APPLE__)
    // The NDK's libc++ has no floating point from_chars, Apple's only from macOS 26.
    if constexpr (std::is_floating_point_v<T>)
    {
        char* d;
#ifdef __APPLE__
        // A null locale is the C locale.
        v = (T)strtod_l(p, &d, nullptr);
#else
        // Bionic's strtod ignores the locale anyway.
        v = (T)std::strtod(p, &d);
#endif
        e = d != p ? d : nullptr;
    }
    else
#endif
    {
        auto r = std::from_chars(p, p + std::strlen(p), v);
        e = r.ec == std::errc() ? r.ptr : nullptr;
    }
    bool ok = e != nullptr;
    // from_chars accepts "nan" and "inf", which no Karma file holds and which would poison the simulation.
    if constexpr (std::is_floating_point_v<T>)
        ok = ok && std::isfinite(v);
    *end = const_cast<char*>(ok ? e : s);
    return ok ? v : T{};
}

// The shortest text that reads back to the same value.
template <class T>
std::string formatReal(T v)
{
    char buf[32];
#ifdef __APPLE__
    // Apple's libc++ has floating point to_chars only from macOS 13.3.
    if constexpr (std::is_floating_point_v<T>)
    {
        for (int digits = 1; ; ++digits)
        {
            snprintf_l(buf, sizeof(buf), nullptr, "%.*g", digits, (double)v);
            if (digits >= std::numeric_limits<T>::max_digits10 || (T)strtod_l(buf, nullptr, nullptr) == v)
                return buf;
        }
    }
    else
#endif
    return std::string(buf, std::to_chars(buf, buf + sizeof(buf), v).ptr);
}
