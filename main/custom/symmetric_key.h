#pragma once

#include <cstdint>

struct symmetric_key_t
{
    uint32_t key_id;
    char key_value[33];
};
