// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <array>
#include <cstddef>

namespace webui
{
template <typename Item, size_t Capacity>
class Recent
{
    static_assert(Capacity > 0);
    std::array<Item, Capacity> entries_{};
    size_t next_ = 0;
    size_t count_ = 0;

public:
    void push(const Item &item)
    {
        entries_[next_] = item;
        next_ = (next_ + 1) % Capacity;
        if (count_ < Capacity)
            ++count_;
    }

    size_t size() const { return count_; }

    Item &newest(size_t index)
    {
        return entries_[(next_ + Capacity - 1 - index) % Capacity];
    }

    const Item &newest(size_t index) const
    {
        return entries_[(next_ + Capacity - 1 - index) % Capacity];
    }

    void clear()
    {
        next_ = 0;
        count_ = 0;
    }
};
}
