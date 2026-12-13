#ifndef ARPER_H
#define ARPER_H

#include <atomic>
#include <thread>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <vector>
#include <cstring>

#include <unistd.h>
#include <netdb.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>

#include "../system/systeminfo.h"

using namespace std::chrono_literals;

/**
 * @brief Represents a control machine discovered via Arping.
 *
 * The ControlMachine class encapsulates the network address, IP address,
 * last seen timestamp, and gRPC port for a discovered control machine.
 */
class ControlMachine
{
    /// Structure containing the socket address information
    struct sockaddr_in m_address;
    /// IP address as a string
    std::string ipAddr;
    /// Timestamp indicating when the machine was last seen
    std::chrono::system_clock::time_point last_seen;
    /// gRPC port number of the control machine
    int m_grpcPort;

public:
    /**
     * @brief Constructs a new ControlMachine object.
     *
     * @param address The socket address of the control machine.
     * @param grpcPort The gRPC port number.
     */
    ControlMachine(const sockaddr_in &address, int grpcPort)
        : m_address(address), m_grpcPort(grpcPort)
    {
        refreshIP();
    }

    /**
     * @brief Returns the gRPC port number.
     *
     * @return int The gRPC port.
     */
    int grpcPort() const;

    /**
     * @brief Sets the gRPC port number.
     *
     * @param newGrpcPort The new gRPC port.
     */
    void setGrpcPort(int newGrpcPort);

    /**
     * @brief Returns a reference to the socket address.
     *
     * @return sockaddr_in& Reference to the socket address.
     */
    sockaddr_in& address();

    /**
     * @brief Returns a const reference to the socket address.
     */
    const sockaddr_in& address() const;

    /**
     * @brief Sets the socket address.
     *
     * @param newAddress The new socket address.
     */
    void setAddress(const sockaddr_in &newAddress);

    /**
     * @brief Gets the last seen timestamp.
     *
     * @return std::chrono::system_clock::time_point Timestamp of last detection.
     */
    std::chrono::system_clock::time_point getLastSeen() const;

    /**
     * @brief Sets the last seen timestamp.
     *
     * @param newLast_seen The new timestamp.
     */
    void setLastSeen(std::chrono::system_clock::time_point newLast_seen);

    /**
     * @brief Gets the IP address as a string.
     *
     * @return std::string The IP address.
     */
    std::string getIpAddr() const;

    /**
     * @brief Refreshes the IP address from the socket address.
     */
    void refreshIP();
};

/**
 * @brief Observer interface to receive ControlMachine discovery events.
 */
class IControlMachineObserver {
public:
    virtual ~IControlMachineObserver() = default;
    virtual void onDiscovered(const ControlMachine &machine) = 0;
};


/**
 * @brief Arping service for discovering control machines.
 *
 * The Arper class provides functionality to start and stop an Arping service.
 * It sends announcements to inform control computers about the robot and listens
 * for responses to update the list of control machine addresses.
 *
 * Announcements go to the broadcast address of every IPv4 interface that is up
 * (255.255.255.255 only leaves through the default-route interface) and to the
 * configured unicast hosts, which reach operators behind a VPN or in another
 * subnet. In keepalive mode (robot already connected) announcements continue at
 * a slower rate, so a restarted operator lists the robot again, and replies are
 * ignored.
 */
class Arper
{
    /// Flag indicating whether the ARP service has been started
    std::atomic<bool> started{false};
    /// Robot is connected: slow announcements, replies ignored
    std::atomic<bool> keepalive_{false};
    /// Announcement period while discovering
    std::chrono::milliseconds discoveryPeriod_{1000};
    /// Announcement period in keepalive mode, ms (written by main, read by the sender)
    std::atomic<long long> keepalivePeriodMs_{3000};
    /// Sender and receiver threads; joined by stopArpingService()
    std::thread sender_;
    std::thread receiver_;
    /// Wakes the sender from its announcement pause on stop
    std::mutex wakeMutex_;
    std::condition_variable wake_;
    /// Unicast announcement targets (host names or IPv4 addresses)
    std::vector<std::string> unicastHosts_;
    /// Guards unicastHosts_
    std::mutex hostsMutex_;
    /// Socket file descriptor for broadcasting
    int bcast_sockfd = -1;
    /// Socket file descriptor for receiving responses
    int recv_sockfd = -1;
    /// Broadcast address structure
    struct sockaddr_in bcast_addr;
    /// Receiving address structure
    struct sockaddr_in recv_addr;

    /// Broadcast port number
    int bcastPort;
    /// ARP ping port number
    int arpingPort;
    /// Message to be sent in the ARP broadcast
    std::string arpMessage;
    /// Appends ":insecure" to the announcement (plaintext operator control).
    std::atomic<bool> insecure_{false};

    /// Observer to notify about discovered control machines
    IControlMachineObserver &observer_;

    /**
     * @brief Sends the announcement to every target of announceTargets().
     *
     * @param broadcastMsg The message to send.
     * @return int Number of targets the message was sent to, negative value on error.
     */
    int sendBroadcastMsg(std::string &broadcastMsg);

    /**
     * @brief Prepares the ARP message.
     *
     * Constructs the ARP message using a fixed prefix and the system's machine ID.
     *
     * @return int 0 on success.
     */
    int getArpMsg();

    /**
     * @brief Sets the parameters for the broadcast and receiving sockets.
     *
     * Configures socket options and binds the receiving socket to the specified ARP port.
     *
     * @param arping_port ARP ping port.
     * @param bcast_port Broadcast port.
     * @return int 0 on success, negative value on error.
     */
    int setSockParams(int arping_port, int bcast_port);

public:
    /**
     * @brief Constructs a new Arper object.
     *
     * @param observer Observer that will receive new ControlMachine events.
     * @param bcastPort Broadcast port number.
     * @param arpingPort ARP ping port number.
     */
    Arper(IControlMachineObserver &observer, int bcastPort, int arpingPort);

    /**
     * @brief Destructor for Arper.
     *
     * Closes open sockets.
     */
    ~Arper();

    /**
     * @brief Starts the ARP ping service.
     *
     * Begins broadcasting ARP messages to inform control computers about the robot.
     * The service runs in separate threads for sending and receiving messages.
     *
     * @return int 0 on success, negative error code on failure.
     */
    int startArpingService();

    /**
     * @brief Sets unicast announcement targets (host names or IPv4 addresses).
     *
     * Hosts are resolved on every announcement, so a target that comes up later
     * (e.g. after a VPN connects) is reached without a restart.
     */
    void setUnicastHosts(std::vector<std::string> hosts);

    /**
     * @brief Switches between discovery and keepalive announcements.
     *
     * @param keepalive true once the robot is connected to an operator.
     * @param period Announcement period in keepalive mode.
     */
    void setKeepalive(bool keepalive, std::chrono::milliseconds period = std::chrono::milliseconds(3000));

    /**
     * @brief Marks the robot as controllable without TLS: the announcement
     * becomes "AMUR:<machine-id>:<arping-port>:insecure". Call before start.
     */
    void setInsecure(bool insecure) { insecure_ = insecure; }

    /**
     * @brief Current announcement destinations: per-interface broadcast
     * addresses (255.255.255.255 if none) plus the resolved unicast hosts,
     * all on the broadcast port, without duplicates.
     */
    std::vector<sockaddr_in> announceTargets();

    /**
     * @brief Stops the ARP ping service.
     *
     * Stops the ARP service and closes the sockets.
     */
    void stopArpingService();
};

#endif // ARPER_H
