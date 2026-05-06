#include "imu.h"
#include "sensorworker.h"
#include "udpworker.h"
#include <mutex>

NavData Imu::readNav() const
{
    NavData nav;
    {
        std::lock_guard<std::mutex> l(m_imuMutex);
        nav.roll  = m_imuData.roll;
        nav.pitch = m_imuData.pitch;
        nav.yaw   = m_imuData.yaw;
    }
    {
        std::lock_guard<std::mutex> l(m_gnssMutex);
        nav.lat      = m_gnssData.lat;
        nav.lon      = m_gnssData.lon;
        nav.alt      = m_gnssData.alt;
        nav.gnssValid = m_gnssData.valid;
    }
    return nav;
}

float Imu::roll()  const { std::lock_guard<std::mutex> l(m_imuMutex); return m_imuData.roll;  }
float Imu::pitch() const { std::lock_guard<std::mutex> l(m_imuMutex); return m_imuData.pitch; }
float Imu::yaw()   const { std::lock_guard<std::mutex> l(m_imuMutex); return m_imuData.yaw;   }

double Imu::lat() const { std::lock_guard<std::mutex> l(m_gnssMutex); return m_gnssData.lat; }
double Imu::lon() const { std::lock_guard<std::mutex> l(m_gnssMutex); return m_gnssData.lon; }
float  Imu::alt() const { std::lock_guard<std::mutex> l(m_gnssMutex); return m_gnssData.alt; }

Imu::Imu()
{
    m_sensor = std::make_unique<SensorWorker>();
    m_udp    = std::make_unique<UdpWorker>();

    m_sensor->setOnStarted ([this]()           { if (m_connectedCb) m_connectedCb(); });
    m_sensor->setOnImuData ([this](ImuData d)   { storeImuData(d);  });
    m_sensor->setOnGnssData([this](GnssData g)  { storeGnssData(g); });
    m_sensor->setOnError   ([this](std::string msg) { if (m_errorCb) m_errorCb(msg); });

    m_udp->setOnError([this](std::string msg) { if (m_errorCb) m_errorCb(msg); });
}

Imu::~Imu()
{
    stop();
    stopUdp();
}

void Imu::start(const std::string &portName)
{
    stop();
    m_sensorThread = std::thread([this, portName]() {
        m_sensor->run(portName);
    });
}

void Imu::stop()
{
    if (m_sensorThread.joinable()) {
        m_sensor->requestStop();
        m_sensorThread.join();
    }
}

void Imu::startUdp(const std::string &targetIp, uint16_t port)
{
    stopUdp();
    m_udpThread = std::thread([this, targetIp, port]() {
        m_udp->run(targetIp, port);
    });
}

void Imu::stopUdp()
{
    if (m_udpThread.joinable()) {
        m_udp->requestStop();
        m_udpThread.join();
    }
}

void Imu::storeImuData(ImuData d)
{
    { std::lock_guard<std::mutex> l(m_imuMutex); m_imuData = d; }
    m_udp->setImuData(d);

    if (m_navCb) {
        NavData nav;
        nav.roll  = d.roll;
        nav.pitch = d.pitch;
        nav.yaw   = d.yaw;
        {
            std::lock_guard<std::mutex> l(m_gnssMutex);
            nav.lat      = m_gnssData.lat;
            nav.lon      = m_gnssData.lon;
            nav.alt      = m_gnssData.alt;
            nav.gnssValid = m_gnssData.valid;
        }
        m_navCb(nav);
    }
}

void Imu::storeGnssData(GnssData g)
{
    { std::lock_guard<std::mutex> l(m_gnssMutex); m_gnssData = g; }
    m_udp->setGnssData(g);
}

void Imu::onNavData  (std::function<void(NavData)>     cb) { m_navCb       = cb; }
void Imu::onConnected(std::function<void()>             cb) { m_connectedCb = cb; }
void Imu::onError    (std::function<void(std::string)>  cb) { m_errorCb     = cb; }
