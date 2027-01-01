// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace webui
{
    struct IpModeChoice
    {
        uint8_t value;
        const char *label;
    };

    inline constexpr std::array ip_mode_choices{
        IpModeChoice{0, "Dual stack - rotate addresses on LCD"},
        IpModeChoice{1, "IPv4 only"},
        IpModeChoice{2, "IPv6 only"},
        IpModeChoice{4, "Dual stack - prefer and display IPv4"},
        IpModeChoice{6, "Dual stack - prefer and display IPv6"},
        IpModeChoice{7, "Layer 2 only - no IP management"},
        IpModeChoice{8, "Dual stack - display address status only"},
        IpModeChoice{9, "Dual stack - hide addresses on LCD"},
    };

    inline bool known_ip_mode(unsigned value)
    {
        for (const auto &choice : ip_mode_choices)
            if (value == choice.value)
                return true;
        return false;
    }

    inline bool supported_ip_mode(unsigned value, unsigned compiled, bool l2_supported)
    {
        if (!known_ip_mode(value))
            return false;
        if (value == 7)
            return l2_supported;
        if (compiled == 1 || compiled == 2 || compiled == 7)
            return value == compiled;
        return true;
    }

    uint8_t effective_ip_mode();

    enum class NetworkField : uint8_t
    {
        host,
        mac,
        ipv4,
        gateway,
        subnet,
        primary_dns,
        secondary_dns,
        count
    };
    constexpr size_t network_field_count = static_cast<size_t>(NetworkField::count);

    struct NetworkSetting
    {
        const char *id;
        uint8_t max_length;
    };

    inline constexpr NetworkSetting network_fields[] = {
        {"HostName", 63},
        {"MACAddress", 17},
        {"StaticIPAddress", 15},
        {"Gateway", 15},
        {"SubnetMask", 15},
        {"PrimaryDNS", 15},
        {"SecondaryDNS", 15},
    };
    static_assert(sizeof(network_fields) / sizeof(*network_fields) == network_field_count);

    struct NetworkSettings
    {
        std::array<std::array<char, 64>, network_field_count> values{};
        bool operator==(const NetworkSettings &) const = default;

        const char *get(NetworkField field) const { return values[static_cast<size_t>(field)].data(); }
    };

    inline bool assign_network_value(NetworkSettings &network, size_t index, const char *text, size_t length)
    {
        if (index >= network_field_count || length > network_fields[index].max_length ||
            std::memchr(text, '\0', length) != nullptr)
            return false;
        auto &value = network.values[index];
        value.fill('\0');
        std::memcpy(value.data(), text, length);
        return true;
    }

    inline bool valid_hostname(const char *text)
    {
        if (*text == '\0' || *text == '-')
            return false;
        for (const char *p = text; *p; ++p)
        {
            const char c = *p;
            if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                  (c >= '0' && c <= '9') || (c == '-' && p[1] != '\0')))
                return false;
        }
        return true;
    }

    inline bool valid_mac(const char *text)
    {
        if (*text == '\0')
            return true;
        if (std::strlen(text) != 17)
            return false;
        unsigned combined = 0;
        for (unsigned i = 0; i < 6; ++i)
        {
            unsigned byte = 0;
            for (unsigned nibble = 0; nibble < 2; ++nibble)
            {
                const char c = text[i * 3 + nibble];
                unsigned value = 0;
                if (c >= '0' && c <= '9')
                    value = c - '0';
                else if (c >= 'a' && c <= 'f')
                    value = c - 'a' + 10;
                else if (c >= 'A' && c <= 'F')
                    value = c - 'A' + 10;
                else
                    return false;
                byte = (byte << 4) | value;
            }
            if ((i != 5 && text[i * 3 + 2] != ':') || (i == 0 && (byte & 1u)))
                return false;
            combined |= byte;
        }
        return combined != 0;
    }

    inline bool parse_ipv4(const char *text, uint32_t &out)
    {
        uint32_t address = 0;
        for (unsigned part = 0; part < 4; ++part)
        {
            if (*text < '0' || *text > '9' || (*text == '0' && text[1] >= '0' && text[1] <= '9'))
                return false;
            unsigned byte = 0;
            do
            {
                byte = byte * 10 + (*text++ - '0');
                if (byte > 255)
                    return false;
            } while (*text >= '0' && *text <= '9');
            address = (address << 8) | byte;
            if (*text++ != (part == 3 ? '\0' : '.'))
                return false;
        }
        out = address;
        return true;
    }

    inline bool unicast_ipv4(uint32_t address)
    {
        const uint32_t first = address >> 24;
        return first > 0 && first != 127 && first < 224;
    }

    inline const char *validate_network(const NetworkSettings &network)
    {
        if (!valid_hostname(network.get(NetworkField::host)))
            return "Host Name must be one DNS label of 1 to 63 letters, digits or interior hyphens.";
        if (!valid_mac(network.get(NetworkField::mac)))
            return "MAC Address must be blank or a nonzero unicast MAC.";
        const char *ipv4 = network.get(NetworkField::ipv4);
        const char *gateway = network.get(NetworkField::gateway);
        const char *subnet = network.get(NetworkField::subnet);
        const char *primary_dns = network.get(NetworkField::primary_dns);
        const char *secondary_dns = network.get(NetworkField::secondary_dns);
        if (*ipv4 == '\0')
            return *gateway || *subnet || *primary_dns || *secondary_dns
                       ? "Clear the IPv4 gateway, subnet and DNS fields to use DHCP."
                       : nullptr;

        uint32_t address = 0, router = 0, mask = 0;
        if (!parse_ipv4(ipv4, address) || !unicast_ipv4(address))
            return "Static IPv4 Address must be a unicast IPv4 address.";
        if (!parse_ipv4(subnet, mask) || mask == 0 || (~mask & (~mask + 1)) != 0 || ~mask < 3)
            return "Static IPv4 requires a contiguous /1 through /30 subnet mask.";
        const uint32_t host = address & ~mask;
        if (host == 0 || host == ~mask)
            return "Static IPv4 Address cannot be the network or broadcast address.";
        if (!parse_ipv4(gateway, router) || (router != 0 && (!unicast_ipv4(router) || router == address ||
                                                             (router & mask) != (address & mask) || (router & ~mask) == 0 || (router & ~mask) == ~mask)))
            return "IPv4 Gateway must be 0.0.0.0 or a different usable address on the same subnet.";
        for (const char *dns : {primary_dns, secondary_dns})
        {
            uint32_t dns_address = 0;
            if (*dns != '\0' && (!parse_ipv4(dns, dns_address) || !unicast_ipv4(dns_address)))
                return "DNS addresses must be blank or valid unicast IPv4 addresses.";
        }
        return nullptr;
    }

    const NetworkSettings &effective_network();
}
