#ifndef NETWORKCONTROLLER_H
#define NETWORKCONTROLLER_H

#include <atomic>
#include <chrono>
#include <mutex>
#include <vector>
#include <iostream>
#include <string>
#include <thread>
#include <memory>
#include <unordered_map>

#include "client.h"
#include "server.h"
#include "arper.h"

/**
 * @brief Controller class for managing network connections, client and server operations.
 *
 * The NetworkController class manages network operations by starting ARP services,
 * running gRPC clients and servers, and maintaining connection status and control machine addresses.
 */
class NetworkController : public IControlMachineObserver
{
public:
    /**
     * @brief Connection states for the network controller.
     */
    enum class ConnectionState {
        Discovering,
        Connecting,
        Connected,
        Reconnecting
    };

    /**
     * @brief Strategy interface for reconnection delays.
     */
    class ReconnectStrategy {
    public:
        virtual ~ReconnectStrategy() = default;
        virtual std::chrono::milliseconds nextDelay(int attempt) const = 0;
    };

    /**
     * @brief Constant backoff strategy used by default.
     */
    class ConstantReconnectStrategy : public ReconnectStrategy {
    public:
        explicit ConstantReconnectStrategy(std::chrono::milliseconds delay) : delay_(delay) {}
        std::chrono::milliseconds nextDelay([[maybe_unused]] int attempt) const override { return delay_; }
    private:
        std::chrono::milliseconds delay_;
    };

private:
    static const char* connectionStateName(ConnectionState state);
    /// Shared pointer to Controls object for network control.
    std::shared_ptr<Controls> controls_;
    /// Shared pointer to Sensors object for sensor data.
    std::shared_ptr<Sensors> sensors_;
    /// Shared pointer to a protobuf GetMapResponse object for map data.
    std::shared_ptr<map_service::GetMapResponse> map_;

    /// Protects clientStatus, connection_state_ and lastConnectedIP (written
    /// by the stream threads, read by ROS nodes).
    mutable std::mutex state_mutex_;
    /// Status returned by the gRPC client.
    grpc::Status clientStatus;

    /// Flag indicating whether a connection is established.
    std::atomic<bool> connected{false};

    /// Map/pose/zone/data stream threads; joined by shutdown().
    std::vector<std::thread> client_threads_;
    /// Running server of runServer(); shut down by shutdown().
    std::unique_ptr<grpc::Server> server_;

    /// Shared pointer to Arper service instance.
    std::shared_ptr<Arper> arpService;

    /// gRPC server service instance.
    grpcServer service;
    /// Shared pointer to gRPC client instance.
    std::shared_ptr<grpcClient> clientPtr;
    std::shared_ptr<grpc::ChannelCredentials> channel_credentials_;

    /// Discovered control machines: filled by the Arper receiver thread,
    /// consumed by runClient() on the main thread.
    std::mutex machines_mutex_;
    std::vector<std::unique_ptr<ControlMachine>> controlMachineAddresses;

    /// Last connected IP address.
    std::string lastConnectedIP;
    /// "host:port" the client currently talks to (under state_mutex_).
    std::string current_target_;
    /// Channel to an operator, with backoff and keepalive arguments.
    std::shared_ptr<grpc::Channel> makeChannel(const std::string &address) const;

    /// Current connection state.
    ConnectionState connection_state_{ConnectionState::Discovering};
    /// Strategy defining reconnection backoff.
    std::unique_ptr<ReconnectStrategy> reconnect_strategy_;

    /// Plaintext operator stream may carry motion and navigation (no TLS configured).
    bool insecure_control_{false};

    /// Guard to avoid spawning multiple clients in parallel.
    bool client_started_{false};
    /// clientPtr is set and its threads run (read by the Arper thread).
    std::atomic<bool> client_ready_{false};

    void setConnectionState(ConnectionState state);
public:
    /**
     * @brief Constructs a NetworkController.
     *
     * @param controlsPtr Shared pointer to the Controls object.
     * @param sensorsPtr Shared pointer to the Sensors object.
     * @param mapPtr Shared pointer to the GetMapResponse protobuf object.
     */
    NetworkController(std::shared_ptr<Controls> controlsPtr,
                      std::shared_ptr<Sensors> sensorsPtr,
                      std::shared_ptr<map_service::GetMapResponse> mapPtr,
                      std::shared_ptr<grpc::ChannelCredentials> credentials = grpc::InsecureChannelCredentials());

    /**
     * @brief Lets the operator stream control the robot without TLS and
     * announces the robot as insecure. Only for robots without certificates;
     * call before startArpingService() and runClient().
     */
    void setInsecureControl(bool insecure) { insecure_control_ = insecure; }

    /// Stops and joins everything shutdown() owns.
    ~NetworkController() override;

    /**
     * @brief Stops discovery and the gRPC streams and joins their threads.
     *
     * Stopping the client revokes the velocity lease, which publishes a zero
     * velocity: call it while the ROS context is still valid (before
     * rclcpp::shutdown()). Idempotent.
     */
    void shutdown();


    /**
     * @brief Starts the ARP ping service.
     *
     * This method initializes and starts the ARP service using the provided broadcast and ARP ports.
     *
     * @param bcastPort Broadcast port number.
     * @param arpingPort ARP service port number.
     * @param unicastHosts Operators announced to directly (VPN, other subnets).
     * @return int Return code from starting the ARP service.
     */
    int startArpingService(int bcastPort, int arpingPort,
                           std::vector<std::string> unicastHosts = {});

    /**
     * @brief Keeps announcing the robot after it connected (slower, replies ignored),
     * so a restarted operator lists it again.
     *
     * @param period Announcement period while connected.
     */
    void keepAnnouncing(std::chrono::milliseconds period);

    /**
     * @brief Stops the ARP ping service.
     */
    void stopArpingService();

    /**
     * @brief Runs the gRPC client with the specified server address.
     *
     * Creates a new gRPC client instance for the provided server address, extracts and stores the IP,
     * and starts separate threads for map and data stream exchange.
     *
     * @param server_address Reference to the server address string (IP and port).
     * @param tryConnectIfFailed If true, will attempt to reconnect if the connection fails.
     * @return int Return code (0 on success).
     */
    int runClient(std::string &server_address, bool tryConnectIfFailed = true); // Server address & port for client

    /**
     * @brief Runs the gRPC client using an unverified control machine.
     *
     * This overload uses the first control machine address in the list and attempts to connect.
     *
     * @param tryConnectToUnverified If true, will try connecting to an unverified control machine.
     * @return int Return code (0 on success, negative if error).
     */
    int runClient(bool tryConnectToUnverified = true); // Server address & port for client

    /**
     * @brief Runs the gRPC server.
     *
     * Starts a gRPC server that listens on the specified address mask and port.
     *
     * @param address_mask Address mask (IP and port) for the server.
     * @return int Return code (0 on success).
     */
    int runServer(std::string &address_mask); // Address mask & port for server

    /**
     * @brief Retrieves the last connected IP address.
     *
     * @return std::string Last connected IP address.
     */
    std::string getLastConnectedIP();

    /**
     * @brief Observer callback invoked when Arper discovers a control machine.
     */
    void onDiscovered(const ControlMachine &machine) override;

    /**
     * @brief Returns the gRPC client instance.
     *
     * @return std::shared_ptr<grpcClient>& Reference to the shared pointer holding the gRPC client.
     */
    std::shared_ptr<grpcClient>& getClientInstance() {
        return clientPtr;
    }
};

#endif // NETWORKCONTROLLER_H
