#pragma once
#include "imu.h"
#include <functional>
#include <string>
#include <vector>
#include <atomic>
#include <chrono>

class SensorWorker {
public:
    SensorWorker() = default;
    ~SensorWorker();

    void setOnStarted (std::function<void()>             cb) { m_onStarted  = cb; }
    void setOnImuData (std::function<void(ImuData)>      cb) { m_onImuData  = cb; }
    void setOnGnssData(std::function<void(GnssData)>     cb) { m_onGnssData = cb; }
    void setOnError   (std::function<void(std::string)>  cb) { m_onError    = cb; }

    void run(const std::string &portName);
    void requestStop() { m_stop = true; }

private:
    bool openSerial(const std::string &port);
    void drainSerial();
    bool waitForAck(uint8_t expectedMid, int timeoutMs,
                    std::vector<uint8_t> *outPayload = nullptr);
    bool writeMsg(const std::vector<uint8_t> &msg);
    void processBuffer();
    void parseMtData2(const uint8_t *payload, int size);

    static std::vector<uint8_t> buildMessage(uint8_t mid,
                                              const uint8_t *data = nullptr,
                                              int len = 0);
    static float   parseFloat(const uint8_t *p);
    static int32_t parseInt32(const uint8_t *p);

    int  m_fd{-1};
    std::vector<uint8_t> m_buf;
    uint32_t  m_packetCount{};
    std::string m_productCode;
    bool m_seenGnssPvt{false};
    bool m_gnssMissingReported{false};
    std::chrono::steady_clock::time_point m_measStart;

    std::atomic<bool> m_stop{false};

    std::function<void()>             m_onStarted;
    std::function<void(ImuData)>      m_onImuData;
    std::function<void(GnssData)>     m_onGnssData;
    std::function<void(std::string)>  m_onError;
};
