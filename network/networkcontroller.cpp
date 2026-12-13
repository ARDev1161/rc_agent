#include "networkcontroller.h"


NetworkController::NetworkController(std::shared_ptr<Controls> controlsPtr,
                                     std::shared_ptr<Sensors> sensorsPtr,
                                     std::shared_ptr<map_service::GetMapResponse> mapPtr,
                                     std::shared_ptr<grpc::ChannelCredentials> credentials) :
    controls_(controlsPtr),
    sensors_(sensorsPtr),
    map_(mapPtr),
    channel_credentials_(std::move(credentials)),
    reconnect_strategy_(std::make_unique<ConstantReconnectStrategy>(std::chrono::milliseconds(1000)))
{
}

NetworkController::~NetworkController()
{
    shutdown();
}

void NetworkController::shutdown()
{
    // Revoke the operator stream first: it publishes the zero velocity, and
    // stopping discovery can block (Arper's sender may be in getaddrinfo with
    // DNS unreachable).
    if (clientPtr) clientPtr->stopStream();
    stopArpingService();
    for (auto &thread : client_threads_) {
        if (thread.joinable()) thread.join();
    }
    client_threads_.clear();
    if (server_) {
        server_->Shutdown(std::chrono::system_clock::now() + std::chrono::seconds(1));
        server_.reset();
    }
}

int NetworkController::startArpingService(int bcastPort, int arpingPort,
                                          std::vector<std::string> unicastHosts)
{
    setConnectionState(ConnectionState::Discovering);
    if(!arpService)
        arpService = std::make_shared<Arper>(*this, bcastPort, arpingPort);
    arpService->setInsecure(insecure_control_);
    for (const auto &host : unicastHosts)
        std::cout << "Announcing also to " << host << std::endl;
    arpService->setUnicastHosts(std::move(unicastHosts));
    std::cout << "Arping service started" << std::endl;

    return arpService->startArpingService();
}

void NetworkController::keepAnnouncing(std::chrono::milliseconds period)
{
    if (!arpService) return;
    arpService->setKeepalive(true, period);
    std::cout << "Announcing every " << period.count() << " ms while connected" << std::endl;
}

namespace {

const std::unordered_map<NetworkController::ConnectionState, const char*> kConnectionStateNames = {
    {NetworkController::ConnectionState::Discovering, "Discovering"},
    {NetworkController::ConnectionState::Connecting,   "Connecting"},
    {NetworkController::ConnectionState::Connected,    "Connected"},
    {NetworkController::ConnectionState::Reconnecting, "Reconnecting"},
};

} // namespace

void NetworkController::stopArpingService()
{
    if (!arpService) return;
    arpService->stopArpingService();
    std::cout << "Arping service stopped" << std::endl;
}

void NetworkController::setConnectionState(ConnectionState state)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    connection_state_ = state;
    std::cout << "Connection state -> " << connectionStateName(state) << std::endl;
}

const char* NetworkController::connectionStateName(ConnectionState state)
{
    if (auto it = kConnectionStateNames.find(state); it != kConnectionStateNames.end()) {
        return it->second;
    }
    return "Unknown";
}

std::string NetworkController::getLastConnectedIP()
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return lastConnectedIP;
}

void NetworkController::onDiscovered(const ControlMachine &machine)
{
    if (client_ready_.load(std::memory_order_acquire)) {
        // Already connected: follow an operator that came back on another
        // address or port, but only while the current link is dead (several
        // operators may answer; a live session is never moved).
        const std::string target = machine.getIpAddr() + ":" + std::to_string(machine.grpcPort());
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (target == current_target_) return;
        }
        if (clientPtr->sinceLastExchange() < std::chrono::seconds(5)) return;
        std::cout << "Operator answered from " << target << ", current link is down: switching" << std::endl;
        clientPtr->retarget(makeChannel(target));
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_target_ = target;
        lastConnectedIP = machine.getIpAddr();
        return;
    }

    // Update existing entry or add new
    std::lock_guard<std::mutex> lock(machines_mutex_);
    for (const auto &control : controlMachineAddresses) {
        if (control->address().sin_addr.s_addr == machine.address().sin_addr.s_addr) {
            control->setLastSeen(machine.getLastSeen());
            control->setGrpcPort(machine.grpcPort());
            return;
        }
    }

    auto control = std::make_unique<ControlMachine>(machine.address(), machine.grpcPort());
    control->setLastSeen(machine.getLastSeen());
    controlMachineAddresses.push_back(std::move(control));
}

std::shared_ptr<grpc::Channel> NetworkController::makeChannel(const std::string &server_address) const
{
    // gRPC's default reconnect backoff grows to 120 s, so after the operator app was
    // restarted the robot could stay "not connected" for a minute or more. Cap it so a
    // restarted AmurCore is picked up within ~2 s. Retry pacing only; no auth change.
    grpc::ChannelArguments args;
    args.SetInt(GRPC_ARG_INITIAL_RECONNECT_BACKOFF_MS, 500);
    args.SetInt(GRPC_ARG_MIN_RECONNECT_BACKOFF_MS, 500);
    args.SetInt(GRPC_ARG_MAX_RECONNECT_BACKOFF_MS, 2000);
    // Notice an operator that vanished without closing TCP (Wi-Fi loss):
    // without pings Read blocks until the kernel TCP timeout (~15 min),
    // so Nav2 goals keep running and the robot does not reconnect.
    args.SetInt(GRPC_ARG_KEEPALIVE_TIME_MS, 10000);
    args.SetInt(GRPC_ARG_KEEPALIVE_TIMEOUT_MS, 5000);
    args.SetInt(GRPC_ARG_KEEPALIVE_PERMIT_WITHOUT_CALLS, 1);
    args.SetInt(GRPC_ARG_HTTP2_MAX_PINGS_WITHOUT_DATA, 0);
    return grpc::CreateCustomChannel(server_address, channel_credentials_, args);
}

int NetworkController::runClient(std::string &server_address, bool tryConnectIfFailed)
{
    // Prevent spawning multiple client instances in parallel; existing one will keep retrying.
    if (client_started_) {
        return connected ? 0 : -1;
    }
    if (!channel_credentials_) return -1;
    client_started_ = true;

    setConnectionState(ConnectionState::Connecting);
    clientPtr = std::make_shared<grpcClient>(
        makeChannel(server_address),
        controls_,
        sensors_,
        map_,
        tryConnectIfFailed
    );
    clientPtr->setInsecureControl(insecure_control_);

    size_t pos = server_address.find(':');
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        lastConnectedIP = server_address.substr(0, pos);
        current_target_ = server_address;
    }

    // The threads hold their own client reference; shutdown() stops and joins them.
    auto run = [this](grpc::Status (grpcClient::*stream)(), std::shared_ptr<grpcClient> client) {
        client_threads_.emplace_back([this, stream, client]() {
            const grpc::Status status = ((*client).*stream)();
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                clientStatus = status;
            }
            if (status.ok()) {
                connected = true;
                setConnectionState(ConnectionState::Connected);
            }
        });
    };
    run(&grpcClient::MapStream, clientPtr);
    run(&grpcClient::PoseStream, clientPtr);
    run(&grpcClient::ZoneStream, clientPtr);
    run(&grpcClient::DataStreamExchange, clientPtr);
    // From now on the Arper thread may use clientPtr (operator retargeting).
    client_ready_.store(true, std::memory_order_release);

    return 0;
}


int NetworkController::runClient(bool tryConnectToUnverified)
{
    if (client_started_) {
        return connected ? 0 : -1;
    }

    std::string curAddr;
    {
        std::lock_guard<std::mutex> lock(machines_mutex_);
        if (controlMachineAddresses.empty())
            return connected ? 0 : -1;
        std::unique_ptr<ControlMachine> cur = std::move(controlMachineAddresses.front());
        controlMachineAddresses.erase(controlMachineAddresses.begin());
        curAddr = cur->getIpAddr();
        if (curAddr == "\0")
            return -2;
        curAddr += ":" + std::to_string(cur->grpcPort());
    }
    std::cout << "Connecting to - " << curAddr << std::endl;
    setConnectionState(ConnectionState::Connecting);
    return runClient(curAddr, true);
}

int NetworkController::runServer(std::string &address_mask)
{
    if (server_) return -1;
    grpc::EnableDefaultHealthCheckService(true);
    grpc::reflection::InitProtoReflectionServerBuilderPlugin();

    // Send protos pointers to server
    service.setProtosPointers(controls_, sensors_);

    grpc::ServerBuilder builder;
    // Listen on the given address without any authentication mechanism.
    builder.AddListeningPort(address_mask, grpc::InsecureServerCredentials());
    builder.RegisterService(&service);

    // BuildAndStart does not block; shutdown() stops the server before
    // `service` is destroyed.
    server_ = builder.BuildAndStart();
    if (!server_) {
        std::cerr << "Failed to start gRPC server on " << address_mask << std::endl;
        return -1;
    }
    std::cout << "Server listening on " << address_mask << std::endl;
    return 0;
}
