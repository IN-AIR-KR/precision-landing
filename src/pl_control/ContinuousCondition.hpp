#pragma once

#include <cstdint>

// A missed condition, clock reversal, or long callback gap starts a new interval.
class ContinuousCondition
{
public:
    bool update(bool satisfied, int64_t now_ns, int64_t duration_ns)
    {
        if (!satisfied) {
            reset();
            return false;
        }
        if (!_active || now_ns < _last || now_ns - _last > 200'000'000) {
            _since = now_ns;
        }
        _active = true;
        _last = now_ns;
        return now_ns - _since >= duration_ns;
    }

    void reset() { _active = false; }

private:
    bool _active = false;
    int64_t _since = 0, _last = 0;
};
