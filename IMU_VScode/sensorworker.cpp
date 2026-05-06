#include "sensorworker.h"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <thread>
#include <chrono>

using namespace std::chrono_literals;

static uint32_t readBE32(const uint8_t *p)
{
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16)
         | (uint32_t(p[2]) <<  8) |  uint32_t(p[3]);
}

SensorWorker::~SensorWorker()
{
    if (m_fd >= 0) {
        ::close(m_fd);
        m_fd = -1;
    }
}

bool SensorWorker::openSerial(const std::string &port)
{
    m_fd = ::open(port.c_str(), O_RDWR | O_NOCTTY);
    if (m_fd < 0) return false;

    struct termios tty{};
    tcgetattr(m_fd, &tty);

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
    tty.c_cflag |= CREAD | CLOCAL;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT |
                     PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;

    tcsetattr(m_fd, TCSANOW, &tty);
    tcflush(m_fd, TCIOFLUSH);
    return true;
}

void SensorWorker::drainSerial()
{
    uint8_t tmp[256];
    while (true) {
        struct pollfd pfd = { m_fd, POLLIN, 0 };
        if (poll(&pfd, 1, 0) <= 0) break;
        if (::read(m_fd, tmp, sizeof(tmp)) <= 0) break;
    }
}

bool SensorWorker::writeMsg(const std::vector<uint8_t> &msg)
{
    const uint8_t *p = msg.data();
    int rem = (int)msg.size();
    while (rem > 0) {
        ssize_t n = ::write(m_fd, p, rem);
        if (n < 0) return false;
        p += n; rem -= (int)n;
    }
    tcdrain(m_fd);
    return true;
}

std::vector<uint8_t> SensorWorker::buildMessage(uint8_t mid,
                                                  const uint8_t *data, int len)
{
    std::vector<uint8_t> msg;
    msg.push_back(0xFA);
    msg.push_back(0xFF);
    msg.push_back(mid);

    if (len < 255) {
        msg.push_back(uint8_t(len));
    } else {
        msg.push_back(0xFF);
        msg.push_back((len >> 8) & 0xFF);
        msg.push_back(len & 0xFF);
    }
    for (int i = 0; i < len; ++i) msg.push_back(data[i]);

    uint8_t sum = 0;
    for (size_t i = 1; i < msg.size(); ++i) sum += msg[i];
    msg.push_back(uint8_t(-sum));
    return msg;
}

bool SensorWorker::waitForAck(uint8_t expectedMid, int timeoutMs,
                               std::vector<uint8_t> *outPayload)
{
    std::vector<uint8_t> buf;
    auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeoutMs);

    while (std::chrono::steady_clock::now() < deadline) {
        int remaining = (int)std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remaining <= 0) break;

        struct pollfd pfd = { m_fd, POLLIN, 0 };
        int r = poll(&pfd, 1, std::min(remaining, 300));
        if (r <= 0) continue;

        uint8_t tmp[512];
        ssize_t n = ::read(m_fd, tmp, sizeof(tmp));
        if (n > 0) buf.insert(buf.end(), tmp, tmp + n);

        while (buf.size() >= 5) {
            auto it = std::find(buf.begin(), buf.end(), 0xFA);
            if (it == buf.end()) { buf.clear(); break; }
            buf.erase(buf.begin(), it);
            if (buf.size() < 4) break;

            if (buf[1] != 0xFF) { buf.erase(buf.begin()); continue; }

            int len = buf[3];
            int hdr = 4;
            if (len == 0xFF) {
                if ((int)buf.size() < 6) break;
                len = (buf[4] << 8) | buf[5];
                hdr = 6;
            }

            const int total = hdr + len + 1;
            if ((int)buf.size() < total) break;

            uint8_t sum = 0;
            for (int i = 1; i < total; ++i) sum += buf[i];
            if (sum != 0) { buf.erase(buf.begin()); continue; }

            const uint8_t mid = buf[2];

            if (mid == expectedMid) {
                if (len > 0 && outPayload)
                    *outPayload = std::vector<uint8_t>(buf.begin() + hdr,
                                                       buf.begin() + hdr + len);
                buf.erase(buf.begin(), buf.begin() + total);
                return true;
            }
            if (mid == 0x42) {
                buf.erase(buf.begin(), buf.begin() + total);
                return false;
            }
            buf.erase(buf.begin(), buf.begin() + total);
        }
    }
    return false;
}

void SensorWorker::run(const std::string &portName)
{
    m_stop = false;

    if (!openSerial(portName)) {
        if (m_onError) m_onError("Seri port acilamadi: " + portName);
        return;
    }

    std::this_thread::sleep_for(200ms);
    drainSerial();

    bool gotConfig = false;
    for (int attempt = 0; attempt < 5 && !gotConfig; ++attempt) {
        std::this_thread::sleep_for(50ms);
        drainSerial();
        writeMsg(buildMessage(0x30));
        gotConfig = waitForAck(0x31, 2000);
        if (!gotConfig) std::this_thread::sleep_for(500ms);
    }
    if (!gotConfig) {
        if (m_onError) m_onError("GoToConfig yanit alinamadi");
        ::close(m_fd); m_fd = -1;
        return;
    }
    std::this_thread::sleep_for(200ms);

    {
        std::vector<uint8_t> pc;
        drainSerial();
        writeMsg(buildMessage(0x1C));
        if (!waitForAck(0x1D, 2000, &pc) || pc.empty()) {
            if (m_onError) m_onError("Product code okunamadi");
            ::close(m_fd); m_fd = -1;
            return;
        }
        m_productCode = std::string(pc.begin(), pc.end());
        while (!m_productCode.empty() && m_productCode.back() == ' ')
            m_productCode.pop_back();

        if (m_productCode.rfind("MTi-7", 0) != 0) {
            if (m_onError) m_onError("Bu surucu sadece MTi-7 ailesi icin yazildi. Bagli cihaz: " + m_productCode);
            ::close(m_fd); m_fd = -1;
            return;
        }
    }

    {
        std::vector<uint8_t> pp;
        drainSerial();
        writeMsg(buildMessage(0x62));
        if (!waitForAck(0x63, 3000, &pp) || pp.empty()) {
            if (m_onError) m_onError("Profil listesi alinamadi");
            ::close(m_fd); m_fd = -1;
            return;
        }

        int entrySize = 22;
        if (pp.size() % 38 == 0 && pp.size() % 22 != 0) entrySize = 38;

        int idxType3 = -1;
        for (int i = 0; i + entrySize <= (int)pp.size(); i += entrySize) {
            if (pp[i + 1] == 3 && idxType3 < 0)
                idxType3 = int(pp[i]);
        }

        if (idxType3 < 0) {
            if (m_onError) m_onError("MTi-7 icin GNSS/INS filtre profili bulunamadi (type 3 yok)");
            ::close(m_fd); m_fd = -1;
            return;
        }

        const uint8_t pf[2] = { uint8_t(idxType3 >> 8), uint8_t(idxType3 & 0xFF) };
        drainSerial();
        writeMsg(buildMessage(0x64, pf, 2));
        if (!waitForAck(0x65, 2000)) {
            if (m_onError) m_onError("GNSS/INS filtre profili set edilemedi");
            ::close(m_fd); m_fd = -1;
            return;
        }

        std::this_thread::sleep_for(1000ms);
        drainSerial();
    }

    static const uint8_t cfgFull[] = {
        0x20, 0x30, 0x00, 0x64,
        0x20, 0x10, 0x00, 0x64,
        0x40, 0x20, 0x00, 0x64,
        0x80, 0x20, 0x00, 0x64,
        0x70, 0x10, 0x00, 0x04,
        0x70, 0x20, 0x00, 0x04
    };
    static const uint8_t cfgNoSat[] = {
        0x20, 0x30, 0x00, 0x64,
        0x20, 0x10, 0x00, 0x64,
        0x40, 0x20, 0x00, 0x64,
        0x80, 0x20, 0x00, 0x64,
        0x70, 0x10, 0x00, 0x04
    };
    static const uint8_t cfgMid[] = {
        0x20, 0x10, 0x00, 0x64,
        0x40, 0x20, 0x00, 0x64,
        0x80, 0x20, 0x00, 0x64,
        0x70, 0x10, 0x00, 0x04
    };
    static const uint8_t cfgMinimal[] = {
        0x20, 0x30, 0x00, 0x64,
        0x40, 0x20, 0x00, 0x64,
        0x80, 0x20, 0x00, 0x64,
        0x70, 0x10, 0x00, 0x04
    };

    struct CfgTry { const uint8_t *data; int size; };
    const CfgTry tries[] = {
        { cfgFull,    (int)sizeof(cfgFull)    },
        { cfgNoSat,   (int)sizeof(cfgNoSat)   },
        { cfgMid,     (int)sizeof(cfgMid)     },
        { cfgMinimal, (int)sizeof(cfgMinimal) }
    };

    bool cfgOk = false;
    for (const auto &t : tries) {
        std::this_thread::sleep_for(100ms);
        drainSerial();
        writeMsg(buildMessage(0xC0, t.data, t.size));
        if (waitForAck(0xC1, 3000)) { cfgOk = true; break; }
        std::this_thread::sleep_for(200ms);
    }
    if (!cfgOk) {
        if (m_onError) m_onError("SetOutputConfig tum denemeler basarisiz");
        ::close(m_fd); m_fd = -1;
        return;
    }

    std::this_thread::sleep_for(100ms);
    drainSerial();
    writeMsg(buildMessage(0x6C));
    waitForAck(0x6D, 3000);

    std::this_thread::sleep_for(100ms);
    drainSerial();
    writeMsg(buildMessage(0x10));
    if (!waitForAck(0x11, 3000)) {
        if (m_onError) m_onError("GoToMeasurement yanit alinamadi");
        ::close(m_fd); m_fd = -1;
        return;
    }

    m_packetCount         = 0;
    m_seenGnssPvt         = false;
    m_gnssMissingReported = false;
    m_measStart           = std::chrono::steady_clock::now();
    m_buf.clear();

    if (m_onStarted) m_onStarted();

    while (!m_stop) {
        struct pollfd pfd = { m_fd, POLLIN, 0 };
        int r = poll(&pfd, 1, 100);
        if (r < 0) {
            if (errno == EINTR) continue;
            if (m_onError) m_onError("Seri port okuma hatasi");
            break;
        }
        if (r == 0) continue;

        uint8_t tmp[1024];
        ssize_t n = ::read(m_fd, tmp, sizeof(tmp));
        if (n > 0) {
            m_buf.insert(m_buf.end(), tmp, tmp + n);
            processBuffer();
        }
    }

    writeMsg(buildMessage(0x30));
    std::this_thread::sleep_for(200ms);

    ::close(m_fd);
    m_fd = -1;
    m_buf.clear();
    m_productCode.clear();
    m_packetCount         = 0;
    m_seenGnssPvt         = false;
    m_gnssMissingReported = false;
}

void SensorWorker::processBuffer()
{
    while ((int)m_buf.size() >= 5) {
        auto it = std::find(m_buf.begin(), m_buf.end(), 0xFA);
        if (it == m_buf.end()) { m_buf.clear(); return; }
        if (it != m_buf.begin()) m_buf.erase(m_buf.begin(), it);
        if ((int)m_buf.size() < 4) return;

        if (m_buf[1] != 0xFF) { m_buf.erase(m_buf.begin()); continue; }

        int len = m_buf[3];
        int hdr = 4;
        if (len == 0xFF) {
            if ((int)m_buf.size() < 6) return;
            len = (m_buf[4] << 8) | m_buf[5];
            hdr = 6;
        }

        const int total = hdr + len + 1;
        if ((int)m_buf.size() < total) return;

        uint8_t sum = 0;
        for (int i = 1; i < total; ++i) sum += m_buf[i];
        if (sum != 0) { m_buf.erase(m_buf.begin()); continue; }

        if (m_buf[2] == 0x36)
            parseMtData2(m_buf.data() + hdr, len);

        m_buf.erase(m_buf.begin(), m_buf.begin() + total);
    }
}

void SensorWorker::parseMtData2(const uint8_t *payload, int size)
{
    ImuData d;
    bool imuParsed = false;

    int off = 0;
    while (off + 3 <= size) {
        const uint16_t xdi     = (uint16_t(payload[off]) << 8) | payload[off + 1];
        const int      sz      = payload[off + 2];
        off += 3;

        if (off + sz > size) break;

        const uint8_t *p       = payload + off;
        const uint16_t xdiType = xdi & 0xFFF0;

        if (sz >= 12) {
            switch (xdiType) {
            case 0x2030:
                d.roll  = parseFloat(p);
                d.pitch = parseFloat(p + 4);
                d.yaw   = parseFloat(p + 8);
                imuParsed = true;
                break;
            case 0x2010: {
                const float q0 = parseFloat(p);
                const float q1 = parseFloat(p + 4);
                const float q2 = parseFloat(p + 8);
                const float q3 = (sz >= 16) ? parseFloat(p + 12) : 0.f;
                d.roll  = std::atan2(2.f*(q0*q1 + q2*q3), 1.f - 2.f*(q1*q1 + q2*q2)) * (180.f/3.14159265f);
                d.pitch = std::asin(std::clamp(2.f*(q0*q2 - q3*q1), -1.f, 1.f))       * (180.f/3.14159265f);
                d.yaw   = std::atan2(2.f*(q0*q3 + q1*q2), 1.f - 2.f*(q2*q2 + q3*q3)) * (180.f/3.14159265f);
                imuParsed = true;
                break;
            }
            case 0x4020:
            case 0x4030:
                d.accX = parseFloat(p);
                d.accY = parseFloat(p + 4);
                d.accZ = parseFloat(p + 8);
                imuParsed = true;
                break;
            case 0x8020:
                d.gyrX = parseFloat(p)     * (180.f/3.14159265f);
                d.gyrY = parseFloat(p + 4) * (180.f/3.14159265f);
                d.gyrZ = parseFloat(p + 8) * (180.f/3.14159265f);
                imuParsed = true;
                break;
            default:
                break;
            }
        }

        if (xdiType == 0x7010 && sz >= 24) {
            m_seenGnssPvt = true;

            GnssData g;
            g.fixType = p[20];
            g.numSV   = p[23];

            if (sz >= 32) {
                g.lon = parseInt32(p + 24) * 1e-7;
                g.lat = parseInt32(p + 28) * 1e-7;
            }
            if (sz >= 36)
                g.alt = parseInt32(p + 32) * 0.001f;
            if (sz >= 48) {
                g.hAcc = readBE32(p + 40) * 0.001f;
                g.vAcc = readBE32(p + 44) * 0.001f;
            }
            g.valid = true;
            if (m_onGnssData) m_onGnssData(g);
        }

        off += sz;
    }

    if (imuParsed) {
        d.valid       = true;
        d.packetCount = ++m_packetCount;
        if (m_onImuData) m_onImuData(d);

        if (!m_seenGnssPvt && !m_gnssMissingReported) {
            auto elapsed = std::chrono::steady_clock::now() - m_measStart;
            if (elapsed > 15s) {
                m_gnssMissingReported = true;
                if (m_onError) m_onError(
                    "MTi-7 measurement modunda ama hic GNSS paketi gelmedi. "
                    "Harici GNSS receiver / daughter card / anten baglantisini kontrol et.");
            }
        }
    }
}

float SensorWorker::parseFloat(const uint8_t *p)
{
    const uint32_t v = readBE32(p);
    float f; std::memcpy(&f, &v, sizeof(f)); return f;
}

int32_t SensorWorker::parseInt32(const uint8_t *p)
{
    const uint32_t u = readBE32(p);
    int32_t v; std::memcpy(&v, &u, sizeof(v)); return v;
}
