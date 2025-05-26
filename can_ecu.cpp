// Fictional cooling fan ECU with a CAN interface, end-to-end protection and UDS diagnostics.
// Software-only: frames arrive on standard input in a candump-like text format and
// responses are written to standard output. No physical bus, vehicle or HIL bench is used.
//
// Input line:  <time_ms> <id>#<hex bytes>        e.g. "10 100#7A01C3"
// Output line: <id>#<hex bytes>                  e.g. "200#01"
//
// 0x100  temperature frame: [temp + 40] [alive counter 0..15] [CRC-8 SAE J1850]
// 0x200  status frame:      bit0 fan, bit1 fail-safe active, bit2 confirmed DTC stored
// 0x7E0  UDS request (ISO-TP), 0x7E8 UDS response (ISO-TP)
#include <algorithm>
#include <array>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

using Bytes = std::vector<std::uint8_t>;

constexpr std::uint32_t kTempId = 0x100, kStatusId = 0x200, kRequestId = 0x7E0, kResponseId = 0x7E8;
constexpr std::uint8_t kDataId = 0x10;           // E2E data ID mixed into the CRC
constexpr int kTimeoutMs = 30;                   // 3 missed cycles at 100 Hz
constexpr int kOnC = 95, kOffC = 90, kMinC = -40, kMaxC = 150;
constexpr int kConfirmAfter = 3, kHealAfter = 3; // debounce counters

// UDS DTC status bits (ISO 14229-1)
constexpr std::uint8_t kTestFailed = 0x01, kPending = 0x04, kConfirmed = 0x08;

enum Fault { kRange, kIntegrity, kTimeout, kFaultCount };
constexpr std::array<std::uint32_t, kFaultCount> kDtcCode = {0x011700, 0x011800, 0xC10000};

std::uint8_t crc8(const Bytes& data) {
    std::uint8_t crc = 0xFF;
    for (std::uint8_t byte : data) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<std::uint8_t>(crc & 0x80 ? (crc << 1) ^ 0x1D : crc << 1);
        }
    }
    return static_cast<std::uint8_t>(crc ^ 0xFF);
}

void send(std::uint32_t id, const Bytes& data) {
    std::cout << std::uppercase << std::hex << std::setfill('0') << std::setw(3) << id << '#';
    for (std::uint8_t byte : data) {
        std::cout << std::setw(2) << static_cast<int>(byte);
    }
    std::cout << std::dec << '\n';
}

// ISO-TP transmit. The tester's flow control frame is accepted but not waited for.
void sendIsoTp(const Bytes& payload) {
    if (payload.size() <= 7) {
        Bytes frame{static_cast<std::uint8_t>(payload.size())};
        frame.insert(frame.end(), payload.begin(), payload.end());
        send(kResponseId, frame);
        return;
    }
    Bytes first{static_cast<std::uint8_t>(0x10 | (payload.size() >> 8)), static_cast<std::uint8_t>(payload.size())};
    first.insert(first.end(), payload.begin(), payload.begin() + 6);
    send(kResponseId, first);
    std::uint8_t sequence = 1;
    for (std::size_t at = 6; at < payload.size(); at += 7, sequence = (sequence + 1) & 0x0F) {
        Bytes frame{static_cast<std::uint8_t>(0x20 | sequence)};
        frame.insert(frame.end(), payload.begin() + at, payload.begin() + std::min(at + 7, payload.size()));
        send(kResponseId, frame);
    }
}

class Ecu {
public:
    void onFrame(int timeMs, std::uint32_t id, const Bytes& data) {
        if (id != kTempId && lastTempMs_ >= 0 && timeMs - lastTempMs_ > kTimeoutMs) {
            lastTempMs_ = timeMs;  // one timeout event per elapsed window
            report({kTimeout}, {kTimeout});
            publish();
        }
        if (id == kTempId) {
            onTemperature(timeMs, data);
        } else if (id == kRequestId) {
            onRequest(data);
        }
    }

private:
    void onTemperature(int timeMs, const Bytes& data) {
        std::vector<Fault> failed;
        if (lastTempMs_ >= 0 && timeMs - lastTempMs_ > kTimeoutMs) {
            failed.push_back(kTimeout);
        }
        lastTempMs_ = timeMs;
        const bool intact = data.size() == 3 && crc8({kDataId, data[0], data[1]}) == data[2] &&
                            (counter_ < 0 || data[1] == ((counter_ + 1) & 0x0F));
        if (data.size() == 3) {
            counter_ = data[1] & 0x0F;
        }
        std::vector<Fault> checked{kTimeout, kIntegrity};
        if (!intact) {
            failed.push_back(kIntegrity);
        } else {
            checked.push_back(kRange);
            temperature_ = data[0] - 40;
            if (data[0] == 0xFF || temperature_ < kMinC || temperature_ > kMaxC) {
                failed.push_back(kRange);
            }
        }
        report(checked, failed);
        if (!failSafe_) {
            if (temperature_ >= kOnC) {
                fan_ = true;
            } else if (temperature_ <= kOffC) {
                fan_ = false;
            }
        }
        publish();
    }

    // Debounce each monitor; any failing sample forces the fan on at once (fail-safe).
    // A monitor that was not checked keeps its state (range is unknown when integrity fails).
    void report(const std::vector<Fault>& checked, const std::vector<Fault>& failed) {
        for (Fault fault : checked) {
            const bool now = std::find(failed.begin(), failed.end(), fault) != failed.end();
            Monitor& m = monitor_[fault];
            if (now) {
                m.good = 0;
                m.status |= kTestFailed | kPending;
                if (++m.bad >= kConfirmAfter) {
                    m.status |= kConfirmed;
                }
            } else if (m.status & kTestFailed && ++m.good >= kHealAfter) {
                m.bad = 0;
                m.status &= static_cast<std::uint8_t>(~(kTestFailed | kPending));
            }
        }
        failSafe_ = false;
        for (const Monitor& m : monitor_) {
            failSafe_ |= (m.status & kTestFailed) != 0;
        }
        if (failSafe_) {
            fan_ = true;
        }
    }

    void publish() const {
        bool stored = false;
        for (const Monitor& m : monitor_) {
            stored |= (m.status & kConfirmed) != 0;
        }
        send(kStatusId, {static_cast<std::uint8_t>(fan_ | failSafe_ << 1 | stored << 2)});
    }

    void onRequest(const Bytes& frame) {
        if (frame.empty() || (frame[0] >> 4) == 0x3) {
            return;  // flow control from the tester
        }
        const std::size_t length = frame[0] & 0x0F;
        if ((frame[0] >> 4) != 0 || length == 0 || length + 1 > frame.size()) {
            return;  // only single-frame requests are supported
        }
        const Bytes request(frame.begin() + 1, frame.begin() + 1 + static_cast<long>(length));
        sendIsoTp(answer(request));
    }

    Bytes negative(std::uint8_t service, std::uint8_t code) const { return {0x7F, service, code}; }

    Bytes answer(const Bytes& r) {
        const std::uint8_t service = r[0];
        switch (service) {
        case 0x10:  // DiagnosticSessionControl
            if (r.size() != 2) return negative(service, 0x13);
            if (r[1] != 0x01 && r[1] != 0x03) return negative(service, 0x12);
            session_ = r[1];
            return {0x50, r[1], 0x00, 0x32, 0x01, 0xF4};
        case 0x3E:  // TesterPresent
            if (r.size() != 2) return negative(service, 0x13);
            return {0x7E, 0x00};
        case 0x22: {  // ReadDataByIdentifier
            if (r.size() != 3) return negative(service, 0x13);
            const int did = r[1] << 8 | r[2];
            if (did == 0x0100) return {0x62, r[1], r[2], static_cast<std::uint8_t>(temperature_ + 40), fan_};
            if (did == 0xF190) {
                Bytes out{0x62, r[1], r[2]};
                for (char c : std::string("FANECU-SIM-0001")) out.push_back(static_cast<std::uint8_t>(c));
                return out;
            }
            return negative(service, 0x31);
        }
        case 0x19: {  // ReadDTCInformation, sub-functions 0x01 count and 0x02 list by status mask
            if (r.size() != 3) return negative(service, 0x13);
            if (r[1] != 0x01 && r[1] != 0x02) return negative(service, 0x12);
            const std::uint8_t mask = r[2], available = kTestFailed | kPending | kConfirmed;
            Bytes list;
            int count = 0;
            for (int fault = 0; fault < kFaultCount; ++fault) {
                const std::uint8_t status = monitor_[fault].status & available;
                if (status & mask) {
                    ++count;
                    const std::uint32_t code = kDtcCode[fault];
                    list.insert(list.end(), {static_cast<std::uint8_t>(code >> 16), static_cast<std::uint8_t>(code >> 8),
                                             static_cast<std::uint8_t>(code), status});
                }
            }
            if (r[1] == 0x01) return {0x59, 0x01, available, 0x01, 0x00, static_cast<std::uint8_t>(count)};
            Bytes out{0x59, 0x02, available};
            out.insert(out.end(), list.begin(), list.end());
            return out;
        }
        case 0x14:  // ClearDiagnosticInformation, extended session only in this fictional ECU
            if (r.size() != 4) return negative(service, 0x13);
            if (session_ != 0x03) return negative(service, 0x7F);
            if ((r[1] << 16 | r[2] << 8 | r[3]) != 0xFFFFFF) return negative(service, 0x31);
            for (Monitor& m : monitor_) m = Monitor{};
            failSafe_ = false;
            return {0x54};
        default:
            return negative(service, 0x11);
        }
    }

    struct Monitor {
        int bad = 0, good = 0;
        std::uint8_t status = 0;
    };
    std::array<Monitor, kFaultCount> monitor_{};
    int lastTempMs_ = -1, counter_ = -1, temperature_ = 20;
    std::uint8_t session_ = 0x01;
    bool fan_ = false, failSafe_ = false;
};

}  // namespace

int main() {
    Ecu ecu;
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream fields(line);
        int timeMs = 0;
        std::string frame;
        if (!(fields >> timeMs >> frame) || frame.find('#') == std::string::npos) {
            continue;
        }
        const std::string id = frame.substr(0, frame.find('#')), hex = frame.substr(frame.find('#') + 1);
        if (hex.size() % 2 || hex.size() > 16) {
            continue;
        }
        Bytes data;
        for (std::size_t at = 0; at < hex.size(); at += 2) {
            data.push_back(static_cast<std::uint8_t>(std::stoi(hex.substr(at, 2), nullptr, 16)));
        }
        ecu.onFrame(timeMs, static_cast<std::uint32_t>(std::stoul(id, nullptr, 16)), data);
    }
}
