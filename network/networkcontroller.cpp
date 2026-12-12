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
    connection_state_ = state;
    std::cout << "Connection state -> " << connectionStateName(connection_state_) << std::endl;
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
    return lastConnectedIP;
}

void NetworkController::onDiscovered(const ControlMachine &machine)
{
    // Update existing entry or add new
    for (ControlMachine* control : controlMachineAddresses) {
        if (control->address().sin_addr.s_addr == machine.address().sin_addr.s_addr) {
            control->setLastSeen(machine.getLastSeen());
            control->setGrpcPort(machine.grpcPort());
            return;
        }
    }

    ControlMachine* control = new ControlMachine(machine.address(), machine.grpcPort());
    control->setLastSeen(machine.getLastSeen());
    controlMachineAddresses.push_back(control);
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
        [&] {
            // gRPC's default reconnect backoff grows to 120 s, so after the operator app was
            // restarted the robot could stay "not connected" for a minute or more. Cap it so a
            // restarted AmurCore is picked up within ~2 s. Retry pacing only; no auth change.
            grpc::ChannelArguments args;
            args.SetInt(GRPC_ARG_INITIAL_RECONNECT_BACKOFF_MS, 500);
            args.SetInt(GRPC_ARG_MIN_RECONNECT_BACKOFF_MS, 500);
            args.SetInt(GRPC_ARG_MAX_RECONNECT_BACKOFF_MS, 2000);
            return grpc::CreateCustomChannel(server_address, channel_credentials_, args);
        }(),
        controls_,
        sensors_,
        map_,
        tryConnectIfFailed
    );
    clientPtr->setInsecureControl(insecure_control_);

    size_t pos = server_address.find(':');
    lastConnectedIP = server_address.substr(0, pos);

    std::thread mapThr([&, this]()
     {
        this->clientStatus = clientPtr->MapStream();
        if(clientStatus.ok())
        {
            connected = true;
            setConnectionState(ConnectionState::Connected);
        }
     }
    );
    mapThr.detach();

    std::thread poseThr([&, this]()
     {
        this->clientStatus = clientPtr->PoseStream();
        if(clientStatus.ok())
        {
            connected = true;
            setConnectionState(ConnectionState::Connected);
        }
     }
    );
    poseThr.detach();

    std::thread zoneThr([&, this]()
     {
        this->clientStatus = clientPtr->ZoneStream();
        if(clientStatus.ok())
        {
            connected = true;
            setConnectionState(ConnectionState::Connected);
        }
     }
    );
    zoneThr.detach();

    std::thread dataThr([&, this]()
     {
        clientStatus = this->clientPtr->DataStreamExchange();
        if(clientStatus.ok())
        {
            connected = true;
            setConnectionState(ConnectionState::Connected);
        }
     }
    );
    dataThr.detach();


    return 0;
}

int NetworkController::runClient(bool tryConnectToUnverified)
{
    if (client_started_) {
        return connected ? 0 : -1;
    }

    if(controlMachineAddresses.empty())
        return -1;

    int attempt = 0;
    while(!controlMachineAddresses.empty())
    {
        ControlMachine *cur = controlMachineAddresses[0];
        std::string curAddr = cur->getIpAddr();
        controlMachineAddresses.erase( controlMachineAddresses.begin() );

        if(curAddr == "\0")
            return -2;

        curAddr += ":" + std::to_string(cur->grpcPort());

        std::cout << "Connecting to - " << curAddr << std::endl;
        setConnectionState(ConnectionState::Connecting);
        return runClient(curAddr, true);
    }

    return connected ? 0 : -1;
}

int NetworkController::runServer(std::string &address_mask)
{
    std::thread thr([this, address_mask]()
     {
      grpc::EnableDefaultHealthCheckService(true);
      grpc::reflection::InitProtoReflectionServerBuilderPlugin();

      // Send protos pointers to server
      service.setProtosPointers(controls_, sensors_);

      // Listen on the given address without any authentication mechanism.
      builder.AddListeningPort(address_mask, grpc::InsecureServerCredentials());

      // Register "service" as the instance through which we'll communicate with
      // clients. In this case it corresponds to an *synchronous* service.
      builder.RegisterService(&service);

      // Finally assemble the server.
      std::unique_ptr<grpc::Server> server(builder.BuildAndStart());
      if (!server) {
          // A failed bind must not dereference a null server in the detached worker.
          std::cerr << "Failed to start gRPC server on " << address_mask << std::endl;
          return;
      }
      std::cout << "Server listening on " << address_mask << std::endl;

      // Wait for the server to shutdown. Note that some other thread must be
      // responsible for shutting down the server for this call to ever return.
      server->Wait();

      std::cout << "Server stopped " << std::endl;
     }
    );
    thr.detach();

    return 0;
}
