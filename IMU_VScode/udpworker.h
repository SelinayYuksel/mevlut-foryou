#pragma once
#include "imu.h"
#include <functional>
#include <string>
#include <mutex>
#include <atomic>

class UdpWorker {
public:
    UdpWorker() = default;
    ~UdpWorker();

    void setOnStatus(std::function<void(bool)>          cb) { m_onStatus = cb; }
    void setOnError (std::function<void(std::string)>   cb) { m_onError  = cb; }

    void run(const std::string &ip, uint16_t port);
    void requestStop() { m_stop = true; }

    void setImuData (ImuData  data);
    void setGnssData(GnssData data);

private:
    void sendOnce(int sock);

    ImuData  m_imuData;
    GnssData m_gnssData;
    std::mutex m_dataMutex;

    uint8_t m_addrBuf[32]{};
    int     m_addrLen{0};

    std::atomic<bool> m_stop{false};

    std::function<void(bool)>           m_onStatus;
    std::function<void(std::string)>    m_onError;
};
