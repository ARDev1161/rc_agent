#ifndef GCLIENT_H
#define GCLIENT_H

#include <atomic>
#include <iostream>
#include <thread>
#include <chrono>
#include <mutex>
#include <cstdint>
#include <vector>
#include <functional>
#include <utility>

#include <grpcpp/grpcpp.h>

#include "robot.grpc.pb.h"

using namespace Robot;

/**
 * @brief gRPC client for communication with the robot server.
 *
 * The grpcClient class encapsulates the functionality for sending sensor data and receiving control commands
 * from the robot server using gRPC. It provides methods for synchronous data exchange, bidirectional streaming,
 * and map streaming.
 */
class grpcClient
{
    /// Stub for making RPC calls; replaced by retarget() (under stub_mutex_).
    std::shared_ptr<ClientOnRobot::Stub> stub_;
    /// Previous stubs stay alive: calls started on them may still be finishing.
    std::vector<std::shared_ptr<ClientOnRobot::Stub>> retired_stubs_;
    mutable std::mutex stub_mutex_;
    /// Shared pointer to the gRPC channel.
    std::shared_ptr<grpc::Channel> clientChannel;
    /// Steady-clock time (ns) of the last successful DataStream exchange; 0 = none.
    std::atomic<std::int64_t> last_exchange_ns_{0};
    std::shared_ptr<ClientOnRobot::Stub> stub() const;

    /// Shared pointer to the Controls object to be updated from the server.
    std::shared_ptr<Controls> controls_;
    /// Shared pointer to the Sensors object for sending sensor data.
    std::shared_ptr<Sensors> sensors_;
    /// Shared pointer to the GetMapResponse protobuf object for map data.
    std::shared_ptr<map_service::GetMapResponse> map_;

    /// Flag indicating whether the streaming has been stopped.
    // A stopped instance never restarts; reconnect constructs a new client.
    std::atomic<bool> stoppedStream{false};
    std::mutex muActiveContexts;
    std::vector<grpc::ClientContext*> activeContexts;
    bool registerStreamContext(grpc::ClientContext &context);
    void unregisterStreamContext(grpc::ClientContext &context);
    /// Plaintext operator stream is trusted for navigation and velocity
    /// (robot without TLS certificates). Off: only mutual TLS peers are.
    std::atomic<bool> insecure_control_{false};
    bool trustedOperator(grpc::ClientContext &context) const;
    /// Flag to indicate whether to retry connection if it fails.
    bool retryConnect;
    /// Delay (in milliseconds) between connection retry attempts.
    int retryDelayMilliseconds = 1000;

    /// Mutex to protect client data.
    std::shared_ptr<std::mutex> muClient;
    /// Mutex to protect map data.
    std::shared_ptr<std::mutex> muMap;

    // Only the single owning authenticated DataStreamExchange may invoke these.
    std::mutex velocity_stream_mutex_;
    std::mutex velocity_hooks_mutex_;
    std::function<bool(const std::string&, const std::string&, std::chrono::milliseconds)> grant_velocity_;
    std::function<bool(const rc::api::v2::VelocityCommand&)> apply_velocity_;
    std::function<void()> revoke_velocity_;
    std::function<bool(const std::string&, const std::string&, std::chrono::milliseconds)> renew_velocity_;

 public:
    void setInsecureControl(bool insecure) { insecure_control_ = insecure; }

    void setVelocityCallbacks(
        std::function<bool(const std::string&, const std::string&, std::chrono::milliseconds)> grant,
        std::function<bool(const rc::api::v2::VelocityCommand&)> apply,
        std::function<void()> revoke)
    {
        std::lock_guard<std::mutex> lock(velocity_hooks_mutex_);
        grant_velocity_ = std::move(grant);
        apply_velocity_ = std::move(apply);
        revoke_velocity_ = std::move(revoke);
    }

    /// Optional: lets a continuously held deadman extend the current lease (see client.cpp).
    /// Without it a lease expires after its fixed duration and needs a release + new press.
    void setVelocityLeaseRenewal(
        std::function<bool(const std::string&, const std::string&, std::chrono::milliseconds)> renew)
    {
        std::lock_guard<std::mutex> lock(velocity_hooks_mutex_);
        renew_velocity_ = std::move(renew);
    }

    /**
     * @brief Constructs a new grpcClient object.
     *
     * Initializes the client stub, sets the channel and references to Controls, Sensors, and Map objects.
     *
     * @param channel Shared pointer to the gRPC channel.
     * @param controlsPtr Shared pointer to the Controls object.
     * @param sensorsPtr Shared pointer to the Sensors object.
     * @param mapPtr Shared pointer to the GetMapResponse protobuf object.
     * @param tryConnectIfFailed Flag indicating whether to retry connecting if the RPC fails.
     */
    grpcClient(std::shared_ptr<grpc::Channel> channel,
               std::shared_ptr<Controls> controlsPtr,
               std::shared_ptr<Sensors> sensorsPtr,
               std::shared_ptr<map_service::GetMapResponse> mapPtr,
               bool tryConnectIfFailed = true);

    /**
     * @brief Performs a synchronous data exchange with the server.
     *
     * Sends the sensor data to the server and receives control commands.
     *
     * @return grpc::Status Status of the RPC call.
     */
    grpc::Status DataExchange();

    /**
     * @brief Performs a bidirectional streaming data exchange.
     *
     * Continuously sends sensor data and receives control commands in a stream.
     *
     * @return grpc::Status Status of the streaming RPC call.
     */
    grpc::Status DataStreamExchange();

    /**
     * @brief Performs a streaming exchange for map data.
     *
     * Continuously sends map data and receives updates from the server.
     *
     * @return grpc::Status Status of the map streaming RPC call.
     */
    grpc::Status MapStream();

    /**
     * @brief Performs a streaming exchange for robot pose data.
     *
     * Continuously sends the latest robot pose and receives updates from the server.
     *
     * @return grpc::Status Status of the pose streaming RPC call.
     */
    grpc::Status PoseStream();

    /**
     * @brief Performs a streaming exchange for zone annotations.
     *
     * Continuously sends the latest zone map and receives updates from the server.
     *
     * @return grpc::Status Status of the zone streaming RPC call.
     */
    grpc::Status ZoneStream();

    /**
     * @brief Stops the current data stream.
     *
     * Cancels in-flight stream contexts (including blocked Read/Write).
     * This is transport cancellation, NOT a robot velocity safety watchdog.
     * A stopped instance cannot restart: reconnect creates a new client.
     */
    void stopStream();

    /**
     * @brief Points the client at another operator (discovery found it on a new
     * address). Running RPCs are cancelled; the streams reconnect through the
     * new channel. The client, its mutexes and velocity hooks stay the same.
     */
    void retarget(std::shared_ptr<grpc::Channel> channel);

    /// Time since the last successful DataStream exchange (max() if none yet).
    std::chrono::steady_clock::duration sinceLastExchange() const;

    /**
     * @brief Returns a shared pointer to the client mutex.
     *
     * @return std::shared_ptr<std::mutex> Shared pointer to the mutex protecting client data.
     */
    std::shared_ptr<std::mutex> getMutex() { return muClient; }

    /**
     * @brief Returns a shared pointer to the map mutex.
     *
     * @return std::shared_ptr<std::mutex> Shared pointer to the mutex protecting map data.
     */
    std::shared_ptr<std::mutex> getMapMutex() { return muMap; }
};

#endif // GCLIENT_H
