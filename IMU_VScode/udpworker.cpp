#include "udpworker.h"

#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <thread>
#include <chrono>

using namespace std::chrono_literals;

static void writeBE32(uint32_t val, uint8_t *p)
{
    p[0] = (val >> 24) & 0xFF;
    p[1] = (val >> 16) & 0xFF;
    p[2] = (val >>  8) & 0xFF;
    p[3] =  val        & 0xFF;
}

UdpWorker::~UdpWorker() = default;

void UdpWorker::setImuData(ImuData data)
{
    std::lock_guard<std::mutex> lk(m_dataMutex);
    m_imuData = data;
}

void UdpWorker::setGnssData(GnssData data)
{
    std::lock_guard<std::mutex> lk(m_dataMutex);
    m_gnssData = data;
}

void UdpWorker::run(const std::string &ip, uint16_t port)
{
    m_stop = false;

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        if (m_onError) m_onError("UDP soket olusturulamadi");
        return;
    }

    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) <= 0) {
        if (m_onError) m_onError("Gecersiz IP adresi");
        ::close(sock);
        return;
    }

    static_assert(sizeof(addr) <= sizeof(m_addrBuf), "addrBuf too small");
    std::memcpy(m_addrBuf, &addr, sizeof(addr));
    m_addrLen = sizeof(addr);

    if (m_onStatus) m_onStatus(true);

    while (!m_stop) {
        std::this_thread::sleep_for(100ms);
        sendOnce(sock);
    }

    ::close(sock);
    if (m_onStatus) m_onStatus(false);
}

void UdpWorker::sendOnce(int sock)
{
    ImuData  imu;
    GnssData gnss;
    {
        std::lock_guard<std::mutex> lk(m_dataMutex);
        imu  = m_imuData;
        gnss = m_gnssData;
    }

    if (!imu.valid) return;

    uint8_t packet[66]{};

    const float imuVals[] = {
        imu.roll,  imu.pitch, imu.yaw,
        imu.accX,  imu.accY,  imu.accZ,
        imu.gyrX,  imu.gyrY,  imu.gyrZ
    };
    for (int i = 0; i < 9; ++i) {
        uint32_t raw; std::memcpy(&raw, &imuVals[i], 4);
        writeBE32(raw, packet + i * 4);
    }

    auto packDouble = [&](int off, double v) {
        uint64_t u; std::memcpy(&u, &v, 8);
        packet[off+0] = (u >> 56) & 0xFF; packet[off+1] = (u >> 48) & 0xFF;
        packet[off+2] = (u >> 40) & 0xFF; packet[off+3] = (u >> 32) & 0xFF;
        packet[off+4] = (u >> 24) & 0xFF; packet[off+5] = (u >> 16) & 0xFF;
        packet[off+6] = (u >>  8) & 0xFF; packet[off+7] =  u        & 0xFF;
    };
    auto packFloat = [&](int off, float v) {
        uint32_t u; std::memcpy(&u, &v, 4);
        writeBE32(u, packet + off);
    };

    packDouble(36, gnss.lat);
    packDouble(44, gnss.lon);
    packFloat (52, gnss.alt);
    packFloat (56, gnss.hAcc);
    packFloat (60, gnss.vAcc);
    packet[64] = gnss.fixType;
    packet[65] = gnss.numSV;

    if (sendto(sock, packet, sizeof(packet), 0,
               (struct sockaddr *)m_addrBuf, (socklen_t)m_addrLen) < 0)
        if (m_onError) m_onError("UDP gonderim hatasi");
}
