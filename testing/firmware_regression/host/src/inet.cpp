// Host inet_pton/inet_ntop for AF_INET and AF_INET6 (RFC 5952 text form).
#include "lwip/sockets.h"

static int parse_ipv4(const char *src, uint8_t out[4])
{
    for (int part = 0; part < 4; ++part)
    {
        if (part > 0 && *src++ != '.')
            return 0;
        if (*src < '0' || *src > '9' || (src[0] == '0' && src[1] >= '0' && src[1] <= '9'))
            return 0;
        unsigned value = 0;
        for (int digits = 0; *src >= '0' && *src <= '9'; ++digits, ++src)
        {
            value = value * 10 + static_cast<unsigned>(*src - '0');
            if (digits == 3 || value > 255)
                return 0;
        }
        out[part] = static_cast<uint8_t>(value);
    }
    return *src == '\0';
}

static int hex_value(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

static int parse_ipv6(const char *src, uint8_t out[16])
{
    uint16_t words[8]{};
    int count = 0, gap = -1;
    if (src[0] == ':' && src[1] == ':')
    {
        gap = 0;
        src += 2;
    }
    else if (*src == ':')
        return 0;
    while (*src != '\0')
    {
        if (count == 8)
            return 0;
        const char *start = src;
        unsigned value = 0;
        int digits = 0;
        for (int v; (v = hex_value(*src)) >= 0; ++src, ++digits)
            value = value * 16 + static_cast<unsigned>(v);
        if (*src == '.')
        {
            uint8_t ipv4[4];
            if (count > 6 || !parse_ipv4(start, ipv4))
                return 0;
            words[count++] = static_cast<uint16_t>((ipv4[0] << 8) | ipv4[1]);
            words[count++] = static_cast<uint16_t>((ipv4[2] << 8) | ipv4[3]);
            break;
        }
        if (digits == 0 || digits > 4)
            return 0;
        words[count++] = static_cast<uint16_t>(value);
        if (*src == '\0')
            break;
        if (*src++ != ':')
            return 0;
        if (*src == ':')
        {
            if (gap >= 0)
                return 0;
            gap = count;
            ++src;
        }
        else if (*src == '\0')
            return 0;
    }
    if (gap < 0 ? count != 8 : count == 8)
        return 0;
    uint16_t full[8]{};
    const int tail = gap < 0 ? 0 : count - gap;
    for (int i = 0; i < count - tail; ++i)
        full[i] = words[i];
    for (int i = 0; i < tail; ++i)
        full[8 - tail + i] = words[count - tail + i];
    for (int i = 0; i < 8; ++i)
    {
        out[2 * i] = static_cast<uint8_t>(full[i] >> 8);
        out[2 * i + 1] = static_cast<uint8_t>(full[i]);
    }
    return 1;
}

int inet_pton(int af, const char *src, void *dst)
{
    if (src == nullptr || dst == nullptr)
        return 0;
    if (af == AF_INET)
        return parse_ipv4(src, static_cast<uint8_t *>(dst));
    if (af == AF_INET6)
        return parse_ipv6(src, static_cast<uint8_t *>(dst));
    errno = EAFNOSUPPORT;
    return -1;
}

const char *inet_ntop(int af, const void *src, char *dst, socklen_t size)
{
    char text[INET6_ADDRSTRLEN];
    const uint8_t *bytes = static_cast<const uint8_t *>(src);
    if (af == AF_INET)
        std::snprintf(text, sizeof(text), "%u.%u.%u.%u", bytes[0], bytes[1], bytes[2], bytes[3]);
    else if (af == AF_INET6)
    {
        uint16_t words[8];
        for (int i = 0; i < 8; ++i)
            words[i] = static_cast<uint16_t>((bytes[2 * i] << 8) | bytes[2 * i + 1]);
        int best = -1, best_length = 1;
        for (int i = 0; i < 8;)
        {
            int j = i;
            while (j < 8 && words[j] == 0)
                ++j;
            if (j - i > best_length)
            {
                best = i;
                best_length = j - i;
            }
            i = j == i ? i + 1 : j;
        }
        size_t used = 0;
        for (int i = 0; i < 8; ++i)
        {
            if (i == best)
            {
                used += static_cast<size_t>(std::snprintf(text + used, sizeof(text) - used, "::"));
                i += best_length - 1;
                continue;
            }
            const bool after_gap = best >= 0 && i == best + best_length;
            used += static_cast<size_t>(std::snprintf(text + used, sizeof(text) - used, "%s%x",
                                                      i == 0 || after_gap ? "" : ":", words[i]));
        }
    }
    else
    {
        errno = EAFNOSUPPORT;
        return nullptr;
    }
    if (std::strlen(text) >= size)
    {
        errno = ENOSPC;
        return nullptr;
    }
    std::strcpy(dst, text);
    return dst;
}
