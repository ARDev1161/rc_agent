#include "arper.h"

#include <algorithm>
#include <iostream>
#include <ifaddrs.h>

Arper::Arper(IControlMachineObserver &observer, int bcastPort, int arpingPort):
    observer_(observer),
    bcastPort(bcastPort),
    arpingPort(arpingPort)
{
}

Arper::~Arper()
{
    stopArpingService();
}

int Arper::getArpMsg()
{
    arpMessage = "AMUR:";
    arpMessage += System::Info::getMachineID();
    if(arpingPort > 0)
        arpMessage += ":" + std::to_string(arpingPort);
    // Operators list the robot as insecure (control without TLS). Older
    // operators read only the first three fields.
    if(insecure_)
        arpMessage += std::string(arpingPort > 0 ? "" : ":0") + ":insecure";
    return 0;
}

int Arper::setSockParams(int arping_port, int bcast_port)
{
    if(bcast_port <= 0)
        bcast_port = arping_port;

    // Create broadcast socket
    bcast_sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (bcast_sockfd == -1) {
        perror("Failed to create broadcast socket");
        return -1;
    }
    // Create receive socket
    recv_sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (recv_sockfd == -1) {
        perror("Failed to create recieve socket");
        return -2;
    }

    int optval = 1;
    // Enable broadcast on the broadcast socket
    if (setsockopt(bcast_sockfd, SOL_SOCKET, SO_BROADCAST, &optval, sizeof optval) == -1) {
        perror("Failed to set broadcast socket options");
        return -3;
    }
    // Enable address reuse on the receive socket
    if (setsockopt(recv_sockfd, SOL_SOCKET, SO_REUSEADDR, &optval, sizeof optval) == -1) {
        perror("Failed to set recieve socket options");
        return -4;
    }

    // Configure the broadcast address and port
    std::memset(&bcast_addr, 0, sizeof bcast_addr);
    bcast_addr.sin_family = AF_INET;
    bcast_addr.sin_port = htons(bcast_port);
    bcast_addr.sin_addr.s_addr = htonl(INADDR_BROADCAST);

    // Configure the receive address and port
    std::memset(&recv_addr, 0, sizeof recv_addr);
    recv_addr.sin_family = AF_INET;
    recv_addr.sin_port = htons(arping_port);
    recv_addr.sin_addr.s_addr = htonl(INADDR_ANY);

    // Bind the receive socket to the specified address and port
    if (bind(recv_sockfd, (struct sockaddr *)&recv_addr, sizeof recv_addr) == -1) {
        perror("Failed to bind recieve socket");
        return -3;
    }

    return 0;
}

void Arper::setUnicastHosts(std::vector<std::string> hosts)
{
    std::lock_guard<std::mutex> lock(hostsMutex_);
    unicastHosts_ = std::move(hosts);
}

void Arper::setKeepalive(bool keepalive, std::chrono::milliseconds period)
{
    if (period.count() > 0)
        keepalivePeriodMs_ = period.count();
    keepalive_ = keepalive;
}

std::vector<sockaddr_in> Arper::announceTargets()
{
    std::vector<sockaddr_in> targets;
    const auto add = [&](in_addr_t addr) {
        const bool seen = std::any_of(targets.begin(), targets.end(), [&](const sockaddr_in &t) {
            return t.sin_addr.s_addr == addr;
        });
        if (seen) return;
        sockaddr_in target = bcast_addr;
        target.sin_addr.s_addr = addr;
        targets.push_back(target);
    };

    // 255.255.255.255 only leaves through the default-route interface; send to
    // the directed broadcast address of every IPv4 interface that is up.
    struct ifaddrs *ifs = nullptr;
    if (getifaddrs(&ifs) == 0) {
        for (struct ifaddrs *it = ifs; it; it = it->ifa_next) {
            if (!it->ifa_addr || it->ifa_addr->sa_family != AF_INET) continue;
            if (!(it->ifa_flags & IFF_UP) || (it->ifa_flags & IFF_LOOPBACK)) continue;
            if (!(it->ifa_flags & IFF_BROADCAST) || !it->ifa_broadaddr) continue;
            add(reinterpret_cast<sockaddr_in *>(it->ifa_broadaddr)->sin_addr.s_addr);
        }
        freeifaddrs(ifs);
    }
    if (targets.empty())
        add(htonl(INADDR_BROADCAST));

    // Operators behind a VPN or in another subnet never see a broadcast.
    std::vector<std::string> hosts;
    {
        std::lock_guard<std::mutex> lock(hostsMutex_);
        hosts = unicastHosts_;
    }
    for (const auto &host : hosts) {
        struct addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        struct addrinfo *res = nullptr;
        if (getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || !res) continue;
        for (struct addrinfo *r = res; r; r = r->ai_next)
            add(reinterpret_cast<sockaddr_in *>(r->ai_addr)->sin_addr.s_addr);
        freeaddrinfo(res);
    }
    return targets;
}

int Arper::sendBroadcastMsg(std::string &broadcastMsg)
{
    if (broadcastMsg.empty()) {
        std::cerr << "Broadcast message is empty!" << std::endl;
        return -1;
    }

    int sent = 0;
    for (const auto &target : announceTargets()) {
        if (sendto(bcast_sockfd, broadcastMsg.c_str(), broadcastMsg.length(), 0,
                   reinterpret_cast<const sockaddr *>(&target), sizeof target) == -1)
            continue; // e.g. unreachable unicast host; other targets still get it
        ++sent;
    }
    return sent;
}

int Arper::startArpingService()
{
    if (started)
        return 0;

    if (arpingPort <= 0 || arpingPort > 65535) {
        std::cerr << "Invalid arpingPort: " << arpingPort << std::endl;
        return -100;
    }
    if (bcastPort <= 0 || bcastPort > 65535) {
        std::cerr << "Invalid bcastPort: " << bcastPort << std::endl;
        return -101;
    }

    if(getArpMsg() != 0)
        return -1;

    if(setSockParams(arpingPort, bcastPort) != 0)
        return -2;

    started = true;

    // Announce every second while discovering, every keepalivePeriod_ once connected.
    sender_ = std::thread([this]()
    {
        while (started) {
            sendBroadcastMsg(arpMessage);
            const auto pause = keepalive_
                ? std::chrono::milliseconds(keepalivePeriodMs_.load()) : discoveryPeriod_;
            std::unique_lock<std::mutex> lock(wakeMutex_);
            wake_.wait_for(lock, pause, [this] { return !started; });
        }
    });


    // Thread to receive responses from the server
    receiver_ = std::thread([this]()
    {
        // Wait for ARP messages while service is active
        while (started) {
            char buffer[1024];
            memset(buffer, 0, sizeof buffer);

            struct sockaddr_in control_addr;
            socklen_t control_addr_len = sizeof(control_addr);

            ssize_t recvlen = recvfrom(recv_sockfd, buffer, sizeof(buffer) - 1, 0, (struct sockaddr *)&control_addr, &control_addr_len);
            if (recvlen < 0) {
                if (started) perror("Failed to receive message");
                continue;
            }
            // Replies keep coming while connected (the operator answers every
            // keepalive announcement): the observer uses them to follow an
            // operator that came back on another address.

            // Process the operator reply "OK:<grpc port>"
            std::string message(buffer, static_cast<size_t>(recvlen));
            std::string separator = ":";
            size_t pos = message.find(separator);
            if(pos != std::string::npos && "OK" == message.substr(0, pos)){
                message.erase(0, pos + separator.length());
                int curGRPCPort = 0;
                try {
                    curGRPCPort = std::stoi(message.substr(0, message.find(separator)));
                } catch (const std::exception &) {
                    continue;
                }
                if (curGRPCPort <= 0 || curGRPCPort > 65535)
                    continue;

                ControlMachine control(control_addr, curGRPCPort);
                control.setLastSeen(std::chrono::system_clock::now());
                observer_.onDiscovered(control);
            }
        }
    });

    return 0;
}

void Arper::stopArpingService()
{
    {
        std::lock_guard<std::mutex> lock(wakeMutex_);
        started = false;
    }
    wake_.notify_all();
    // shutdown() wakes the receiver blocked in recvfrom(). The sockets are
    // closed only after both threads are joined: a closed descriptor number
    // can be reused by another socket while a thread still uses it.
    if (recv_sockfd != -1)
        shutdown(recv_sockfd, SHUT_RDWR);
    if (sender_.joinable()) sender_.join();
    if (receiver_.joinable()) receiver_.join();

    if (bcast_sockfd != -1) {
        close(bcast_sockfd);
        bcast_sockfd = -1;
    }
    if (recv_sockfd != -1) {
        close(recv_sockfd);
        recv_sockfd = -1;
    }
}


std::chrono::system_clock::time_point ControlMachine::getLastSeen() const
{
    return last_seen;
}

void ControlMachine::setLastSeen(std::chrono::system_clock::time_point newLast_seen)
{
    last_seen = newLast_seen;
}

std::string ControlMachine::getIpAddr() const
{
    return ipAddr;
}

void ControlMachine::refreshIP()
{
    // INET6_ADDRSTRLEN is expected to be larger than INET_ADDRSTRLEN.
    // This may be necessary if IPv6 is not supported and INET6_ADDRSTRLEN is defined as 0,
    // but such cases are very unlikely.
    char s[INET6_ADDRSTRLEN > INET_ADDRSTRLEN ? INET6_ADDRSTRLEN : INET_ADDRSTRLEN] = "\0";

    switch(m_address.sin_family) {
    case AF_INET:
        inet_ntop(AF_INET, &(m_address.sin_addr), s, INET_ADDRSTRLEN);
        break;

    case AF_INET6:
        inet_ntop(AF_INET, &(m_address.sin_addr), s, INET_ADDRSTRLEN);
        break;

    default:
        std::cerr << "Unknown address family (AF)" << std::endl;
    }

    ipAddr = s;
}

int ControlMachine::grpcPort() const
{
    return m_grpcPort;
}

void ControlMachine::setGrpcPort(int newGrpcPort)
{
    m_grpcPort = newGrpcPort;
}

sockaddr_in& ControlMachine::address()
{
    return m_address;
}

const sockaddr_in& ControlMachine::address() const
{
    return m_address;
}

void ControlMachine::setAddress(const sockaddr_in &newAddress)
{
    m_address = newAddress;
}
