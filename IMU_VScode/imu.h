#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <thread>
#include <mutex>
#include <memory>

struct NavData {
    float  roll{}, pitch{}, yaw{};
    double lat{},  lon{};
    float  alt{};
    bool   gnssValid{};
};

struct ImuData {
    float    roll{}, pitch{}, yaw{};
    float    accX{}, accY{}, accZ{};
    float    gyrX{}, gyrY{}, gyrZ{};
    uint32_t packetCount{};
    bool     valid{};
};

struct GnssData {
    double  lat{}, lon{};
    float   alt{};
    float   hAcc{}, vAcc{};
    uint8_t fixType{};
    uint8_t numSV{};
    bool    valid{};
};

class SensorWorker;
class UdpWorker;

class Imu {
public:
    Imu();
    ~Imu();

    void start   (const std::string &portName);
    void stop    ();
    void startUdp(const std::string &targetIp, uint16_t port);
    void stopUdp ();

    NavData readNav() const;

    float roll()  const;
    float pitch() const;
    float yaw()   const;

    double lat() const;
    double lon() const;
    float  alt() const;

    void onNavData  (std::function<void(NavData)>      cb);
    void onConnected(std::function<void()>              cb);
    void onError    (std::function<void(std::string)>  cb);

private:
    void storeImuData (ImuData  d);
    void storeGnssData(GnssData g);

    std::unique_ptr<SensorWorker> m_sensor;
    std::unique_ptr<UdpWorker>    m_udp;

    std::thread m_sensorThread;
    std::thread m_udpThread;

    ImuData            m_imuData;
    GnssData           m_gnssData;
    mutable std::mutex m_imuMutex;
    mutable std::mutex m_gnssMutex;

    std::function<void(NavData)>      m_navCb;
    std::function<void()>             m_connectedCb;
    std::function<void(std::string)>  m_errorCb;
};
