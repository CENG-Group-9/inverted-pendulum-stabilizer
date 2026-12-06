#pragma once

#include <string_view>

#include "state_sample.h"

namespace pendulum::firmware {

// Bir bağlantıdan gelen tam satırı alan taraf (Communication Controller)
class ILineSink {
public:
    virtual ~ILineSink() = default;
    // Bağlantının kendi görevinden çağrılır; hızlı dönmelidir
    virtual void on_line(CommandSource source, std::string_view line) = 0;

protected:
    ILineSink() = default;
    ILineSink(const ILineSink&) = default;
    ILineSink& operator=(const ILineSink&) = default;
};

// Satır tabanlı metin bağlantısı (PC USB seri, mobil WebSocket)
class ITextLink {
public:
    virtual ~ITextLink() = default;
    // Yalnızca Communication Controller görevinden çağrılır; metin bir ya da daha çok '\n' ile biten satırdır
    virtual void send(std::string_view text) = 0;
    [[nodiscard]] virtual bool is_connected() const = 0;

protected:
    ITextLink() = default;
    ITextLink(const ITextLink&) = default;
    ITextLink& operator=(const ITextLink&) = default;
};

} // namespace pendulum::firmware
