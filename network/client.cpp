#include <cmath>
#include "client.h"
#include <cstdint>
#include <algorithm>
#include <random>
#include <sstream>
#include <grpcpp/grpcpp.h>

namespace {

std::string newVelocityIdentity()
{
    std::random_device random;
    std::ostringstream out;
    for (int i = 0; i < 8; ++i) out << std::hex << random() << '-';
    return out.str();
}

bool authenticatedVelocityPeer(grpc::ClientContext &context)
{
    const auto auth = context.auth_context();
    if (!auth || !auth->IsPeerAuthenticated()) return false;
    const auto transport = auth->FindPropertyValues("transport_security_type");
    return transport.size() == 1 && transport.front() == "ssl";
}

} // namespace

bool grpcClient::trustedOperator(grpc::ClientContext &context) const
{
    return authenticatedVelocityPeer(context) || insecure_control_.load();
}

namespace {

template<typename UnregisterFn>
struct ActiveContextGuard {
    grpc::ClientContext &context;
    UnregisterFn &unregisterContext;
    ~ActiveContextGuard() { unregisterContext(context); }
};

template<typename StreamT, typename FactoryFn, typename PumpFn,
         typename RegisterFn, typename UnregisterFn>
grpc::Status runStreamWithRetry(const std::string &stream_name,
                                std::atomic<bool> &stopped_flag,
                                int retry_delay_ms,
                                bool retry_enabled,
                                RegisterFn &&register_context,
                                UnregisterFn &&unregister_context,
                                FactoryFn &&stream_factory,
                                PumpFn &&pump_loop)
{
    grpc::Status status(grpc::StatusCode::CANCELLED, "Stream was stopped");

    while (!stopped_flag.load()) {
        grpc::ClientContext context;
        if (!register_context(context)) {
            return grpc::Status(grpc::StatusCode::CANCELLED, "Stream was stopped");
        }
        ActiveContextGuard<UnregisterFn> context_guard{context, unregister_context};
        auto stream = stream_factory(context);
        if (!stream) {
            // Stream creation can fail transiently during reconnect. Keep the
            // configured retry policy instead of terminating this worker.
            status = grpc::Status(grpc::StatusCode::UNAVAILABLE, "Stream factory returned null");
        } else {
            pump_loop(*stream, context);
            stream->WritesDone();
            status = stream->Finish();
        }
        // An OK Finish after peer EOF is still a closed live stream.
        // Reconnect when requested, but preserve one-shot and explicit stop.
        if (status.ok() && (!retry_enabled || stopped_flag.load())) {
            break;
        }
        if (!status.ok()) {
            std::cout << "Error " << status.error_code() << " : " << status.error_message() << std::endl;
            std::cout << stream_name << " rpc failed." << std::endl;
            if (!retry_enabled || stopped_flag.load()) {
                break;
            }
        }
        constexpr int kSleepStepMs = 10;
        for (int elapsed = 0;
             elapsed < retry_delay_ms && !stopped_flag.load();
             elapsed += kSleepStepMs) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(std::min(kSleepStepMs, retry_delay_ms - elapsed)));
        }
    }

    // Shutdown is terminal even when it interrupts retry backoff after a
    // transient UNAVAILABLE; callers must not mistake this for a live failure.
    if (stopped_flag.load()) {
        return grpc::Status(grpc::StatusCode::CANCELLED, "Stream was stopped");
    }
    return status;
}

bool poseEquals(const map_service::Pose &a, const map_service::Pose &b)
{
    return a.position_x() == b.position_x() &&
           a.position_y() == b.position_y() &&
           a.position_z() == b.position_z() &&
           a.orientation_x() == b.orientation_x() &&
           a.orientation_y() == b.orientation_y() &&
           a.orientation_z() == b.orientation_z() &&
           a.orientation_w() == b.orientation_w();
}

} // namespace

grpcClient::grpcClient(std::shared_ptr<grpc::Channel> channel,
               std::shared_ptr<Controls> controlsPtr,
               std::shared_ptr<Sensors> sensorsPtr,
               std::shared_ptr<map_service::GetMapResponse> mapPtr,
               bool tryConnectIfFailed)
      : stub_(std::shared_ptr<ClientOnRobot::Stub>(ClientOnRobot::NewStub(channel))),
        retryConnect(tryConnectIfFailed),
        controls_(controlsPtr),
        sensors_(sensorsPtr),
        map_(mapPtr),
        muClient(std::make_shared<std::mutex>()),
        muMap(std::make_shared<std::mutex>())
{
    clientChannel = channel;
    std::cout << "Client started" << std::endl;
}

namespace {

// A sync stream keeps a raw pointer to its channel; the stub owns the channel.
// The returned stream owns the stub that created it, so retarget() may replace
// the client's stub at any time without freeing a channel still in use.
template <typename Stream>
std::shared_ptr<Stream> streamHoldingStub(std::shared_ptr<ClientOnRobot::Stub> stub,
                                          std::unique_ptr<Stream> stream)
{
    if (!stream) return nullptr;
    return std::shared_ptr<Stream>(stream.release(),
                                   [stub = std::move(stub)](Stream *p) { delete p; });
}

} // namespace

std::shared_ptr<ClientOnRobot::Stub> grpcClient::stub() const
{
    std::lock_guard<std::mutex> lock(stub_mutex_);
    return stub_;
}

void grpcClient::retarget(std::shared_ptr<grpc::Channel> channel)
{
    {
        std::lock_guard<std::mutex> lock(stub_mutex_);
        // Streams and calls started on the old stub own it until they finish
        // (streamHoldingStub / call_stub); once the cancelled ones end, the old
        // channel is released and stops reconnecting to the previous operator.
        stub_ = std::shared_ptr<ClientOnRobot::Stub>(ClientOnRobot::NewStub(channel));
        clientChannel = std::move(channel);
    }
    last_exchange_ns_ = 0;
    // Not a stop: the retry loops reconnect through the new stub.
    std::lock_guard<std::mutex> lock(muActiveContexts);
    for (auto *context : activeContexts) context->TryCancel();
}

std::chrono::steady_clock::duration grpcClient::sinceLastExchange() const
{
    const auto last = last_exchange_ns_.load();
    if (last == 0) return std::chrono::steady_clock::duration::max();
    return std::chrono::steady_clock::now().time_since_epoch() - std::chrono::nanoseconds(last);
}

// Assembles the client's payload, sends it and presents the response back from the server.
grpc::Status grpcClient::DataExchange()
{
    for (;;) {
        if (stoppedStream.load()) {
            return grpc::Status(grpc::StatusCode::CANCELLED, "Client was stopped");
        }
        Sensors snapshot;
        {
            std::lock_guard<std::mutex> lock(*muClient);
            snapshot = *sensors_;
        }
        // Bound each attempt and never hold ROS callback mutex across I/O.
        Controls reply;
        grpc::ClientContext context;
        if (!registerStreamContext(context)) {
            return grpc::Status(grpc::StatusCode::CANCELLED, "Client was stopped");
        }
        // Registration also lets stopStream interrupt an in-flight unary RPC.
        auto unregister = [this](grpc::ClientContext &ctx) { unregisterStreamContext(ctx); };
        ActiveContextGuard<decltype(unregister)> context_guard{context, unregister};
        context.set_deadline(std::chrono::system_clock::now() + std::chrono::seconds(3));
        // Holds the stub (and its channel) for the whole call even if retarget()
        // swaps it meanwhile.
        const auto call_stub = stub();
        grpc::Status status = call_stub->DataExchange(&context, snapshot, &reply);
        if (stoppedStream.load()) {
            return grpc::Status(grpc::StatusCode::CANCELLED, "Client was stopped");
        }
        if (status.ok()) {
            std::lock_guard<std::mutex> lock(*muClient);
            if (stoppedStream.load()) {
                return grpc::Status(grpc::StatusCode::CANCELLED, "Client was stopped");
            }
            reply.clear_velocity_command();
            reply.clear_request_velocity_lease();
            reply.clear_navcontrol(); // Unary exchange cannot submit operator commands.
            reply.clear_video_config();
            reply.clear_speech();
            reply.clear_audio();
            reply.clear_chat();
            reply.clear_zone_rename();
            *controls_ = std::move(reply);
            return status;
        }
        // A failed unary exchange invalidates the previous operator snapshot.
        // Retrying must never expose commands from a dead connection to ROS.
        {
            std::lock_guard<std::mutex> lock(*muClient);
            if (controls_) controls_->Clear();
        }
        std::cout << "DataExchange rpc failed: " << status.error_message() << std::endl;
        if (!retryConnect) {
            return status;
        }
        constexpr int kSleepStepMs = 10;
        for (int elapsed = 0;
             elapsed < retryDelayMilliseconds && !stoppedStream.load();
             elapsed += kSleepStepMs) {
            std::this_thread::sleep_for(std::chrono::milliseconds(
                std::min(kSleepStepMs, retryDelayMilliseconds - elapsed)));
        }
    }
}

bool grpcClient::registerStreamContext(grpc::ClientContext &context)
{
    std::lock_guard<std::mutex> lock(muActiveContexts);
    if (stoppedStream.load()) {
        return false;
    }
    activeContexts.push_back(&context);
    return true;
}

void grpcClient::unregisterStreamContext(grpc::ClientContext &context)
{
    std::lock_guard<std::mutex> lock(muActiveContexts);
    const auto it = std::find(activeContexts.begin(), activeContexts.end(), &context);
    if (it != activeContexts.end()) {
        activeContexts.erase(it);
    }
}

void grpcClient::stopStream()
{
    stoppedStream.store(true);
    {
        std::lock_guard<std::mutex> lock(velocity_hooks_mutex_);
        if (revoke_velocity_) revoke_velocity_();
    }
    // A disconnected operator must not leave its last control snapshot live.
    // This is state invalidation, not an authorized ROS motion/stop command.
    {
        std::lock_guard<std::mutex> lock(*muClient);
        if (controls_) controls_->Clear();
    }
    std::lock_guard<std::mutex> lock(muActiveContexts);
    for (auto *context : activeContexts) {
        context->TryCancel();
    }
    std::cout << "Client stopped" << std::endl;
}

// Rely on stream Write/Read status, not GetState(): new channels can be CONNECTING.
// Gating on READY before the first write silently loses the initial snapshot.
grpc::Status grpcClient::DataStreamExchange()
{
    return runStreamWithRetry<grpc::ClientReaderWriter<Sensors, Controls>>(
        "DataStreamExchange",
        stoppedStream,
        retryDelayMilliseconds,
        retryConnect,
        [this](grpc::ClientContext &context) { return registerStreamContext(context); },
        [this](grpc::ClientContext &context) { unregisterStreamContext(context); },
        [this](grpc::ClientContext &context) {
            const auto call_stub = stub();
            auto stream = streamHoldingStub(call_stub, call_stub->DataStreamExchange(&context));
            if (!stream) {
                // Failed stream creation must invalidate the previous command
                // snapshot just like EOF and reconnect do.
                std::lock_guard<std::mutex> lock(*muClient);
                if (controls_) controls_->Clear();
            }
            return stream;
        },
        [this](grpc::ClientReaderWriter<Sensors, Controls> &stream, grpc::ClientContext &context) {
            using Clock = std::chrono::steady_clock;
            std::unique_lock<std::mutex> owner(velocity_stream_mutex_, std::try_to_lock);
            rc::api::v2::VelocityLease lease;
            std::string session;
            // A fresh transport must observe released deadman before arming.
            // A held request carried over a reconnect is not a new operator action.
            bool request_held = true;
            bool received_command = false;
            Clock::time_point lease_deadline{};
            const auto revoke = [&]() {
                if (lease.granted() && revoke_velocity_) revoke_velocity_();
                lease.Clear();
                received_command = false;
            };
            // Pace the lock-step exchange: unpaced it ran ~1450 round trips/s per direction
            // on localhost TLS (~1 CPU core in each peer). 50 Hz refreshes velocity commands
            // far inside the operator TTL (<= 250 ms) and the 50 ms local watchdog; the wait
            // happens before the send, so the round-trip TTL deduction (now - sent) is
            // unaffected and the first exchange of a stream is immediate.
            constexpr auto exchange_period = std::chrono::milliseconds(20);
            // Lease length, and how close to its end a continuously held deadman renews it.
            // Before this, driving stopped every 30 s until the operator released and pressed
            // the deadman again. Renewal keeps the same session/lease identity and happens only
            // right after an admitted command; release, a rejected command, stale TTL, stream
            // loss and the local watchdog still revoke immediately.
            constexpr auto lease_duration = std::chrono::milliseconds(30000);
            constexpr auto lease_renew_margin = std::chrono::milliseconds(10000);
            auto next_exchange = Clock::now();
            while (!stoppedStream)
            {
                std::this_thread::sleep_until(next_exchange);
                next_exchange = std::max(next_exchange + exchange_period, Clock::now());
                if (stoppedStream) break;
                Sensors outgoing;
                {
                    // ROS callbacks must not wait on potentially stalled network I/O.
                    std::lock_guard<std::mutex> lock(*muClient);
                    outgoing = *sensors_;
                }
                outgoing.clear_velocity_lease();
                if (lease.granted()) *outgoing.mutable_velocity_lease() = lease;
                const auto sent = Clock::now();
                if (!stream.Write(outgoing)) {
                    break;
                }
                Controls incoming;
                if (!stream.Read(&incoming)) {
                    break;
                }
                last_exchange_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    Clock::now().time_since_epoch()).count();
                // Diagnostic/fixture streams can exchange telemetry, but
                // only the primary stream may update the control snapshot.
                if (!owner.owns_lock()) continue;
                {
                    std::lock_guard<std::mutex> lock(velocity_hooks_mutex_);
                    if (owner.owns_lock() && !stoppedStream.load() &&
                        trustedOperator(context) && outgoing.has_robot_info() &&
                        outgoing.robot_info().has_base() && grant_velocity_ &&
                        apply_velocity_ && revoke_velocity_) {
                        const auto now = Clock::now();
                        const bool request = incoming.request_velocity_lease();
                        if (!request || (lease.granted() && now >= lease_deadline)) revoke();
                        if (request && !request_held && !lease.granted() &&
                            !incoming.has_velocity_command()) {
                            std::string token;
                            try {
                                if (session.empty()) session = newVelocityIdentity();
                                token = newVelocityIdentity();
                            } catch (const std::exception &) {
                                // Fail closed if the local identity source fails.
                                token.clear();
                            }
                            constexpr auto duration = lease_duration;
                            if (!token.empty() && grant_velocity_(session, token, duration)) {
                                lease.set_robot_id(outgoing.robot_info().robot_id());
                                lease.set_session_id(session);
                                lease.set_lease_id(token);
                                lease.set_duration_ms(duration.count());
                                lease.set_granted(true);
                                lease_deadline = now + duration;
                            }
                        }
                        request_held = request;
                        if (lease.granted() && incoming.has_velocity_command()) {
                            auto cmd = incoming.velocity_command();
                            const auto elapsed = std::chrono::ceil<std::chrono::milliseconds>(now - sent).count();
                            const auto ttl = cmd.velocity().valid_for_ms();
                            if (!cmd.deadman() || !cmd.has_velocity() ||
                                cmd.robot_id() != lease.robot_id() ||
                                cmd.session_id() != lease.session_id() ||
                                cmd.lease_id() != lease.lease_id() ||
                                ttl > 1000 || elapsed >= ttl) {
                                revoke();
                            } else {
                                cmd.mutable_velocity()->set_valid_for_ms(ttl - elapsed);
                                if (!apply_velocity_(cmd)) revoke();
                                else {
                                    received_command = true;
                                    if (renew_velocity_ && request && lease_deadline - now < lease_renew_margin &&
                                        renew_velocity_(lease.session_id(), lease.lease_id(), lease_duration))
                                        lease_deadline = now + lease_duration;
                                }
                            }
                        } else if (received_command) {
                            revoke();
                        }
                    } else if (owner.owns_lock()) {
                        revoke();
                    }
                }
                // The generic Controls snapshot must never be a second motion path.
                incoming.clear_velocity_command();
                incoming.clear_request_velocity_lease();
                if (incoming.has_zone_rename() && (incoming.zone_rename().robot_id().empty() ||
                    incoming.zone_rename().robot_id() != outgoing.robot_info().robot_id()))
                    incoming.clear_zone_rename();
                if (!trustedOperator(context) || !outgoing.has_robot_info()) {
                    incoming.clear_navcontrol();
                    incoming.clear_video_config();
                    incoming.clear_speech();
                    incoming.clear_audio();
                    incoming.clear_chat();
                    incoming.clear_zone_rename();
                }
                {
                    std::lock_guard<std::mutex> lock(*muClient);
                    // A late reply must not revive controls after shutdown.
                    if (stoppedStream.load()) {
                        break;
                    }
                    *controls_ = std::move(incoming);
                }
            }
            if (owner.owns_lock()) {
                std::lock_guard<std::mutex> lock(velocity_hooks_mutex_);
                revoke();
            }
            // EOF or network failure invalidates the operator snapshot even
            // when automatic reconnect is enabled. A new stream must deliver
            // fresh controls; never reuse commands from a dead connection.
            if (owner.owns_lock()) {
                std::lock_guard<std::mutex> lock(*muClient);
                if (controls_) controls_->Clear();
            }
        }
    );
}

grpc::Status grpcClient::MapStream()
{
    return runStreamWithRetry<grpc::ClientReaderWriter<map_service::GetMapResponse, map_service::GetMapRequest>>(
        "MapStream",
        stoppedStream,
        retryDelayMilliseconds,
        retryConnect,
        [this](grpc::ClientContext &context) { return registerStreamContext(context); },
        [this](grpc::ClientContext &context) { unregisterStreamContext(context); },
        [this](grpc::ClientContext &context) {
            // Never hold the ROS map mutex while creating an RPC stream.
            {
                std::lock_guard<std::mutex> lock(*muMap);
                if (!map_) {
                    return std::shared_ptr<grpc::ClientReaderWriter<map_service::GetMapResponse, map_service::GetMapRequest>>(nullptr);
                }
            }
            const auto call_stub = stub();
            return streamHoldingStub(call_stub, call_stub->MapStream(&context));
        },
        [this](grpc::ClientReaderWriter<map_service::GetMapResponse, map_service::GetMapRequest> &stream, grpc::ClientContext &) {
            map_service::GetMapRequest request;
            std::uint64_t last_seq = 0;
            bool has_seq = false;
            using Clock = std::chrono::steady_clock;
            constexpr auto heartbeat_interval = std::chrono::milliseconds(500);
            auto next_heartbeat = Clock::now();
            const int idle_sleep_ms = 10;

            while (!stoppedStream)
            {
                map_service::GetMapResponse outgoing;
                bool changed = false;
                {
                    // Sequence and payload must describe the SAME snapshot.
                    // No map hashing, and no mutex held over gRPC Write/Read.
                    std::lock_guard<std::mutex> lock(*muMap);
                    if (map_ && map_->has_map() && ((map_->map().width() == 0 && map_->map().height() == 0 && map_->map().data().empty()) ||
                         (map_->map().width() > 0 && map_->map().height() > 0 &&
                           std::isfinite(map_->map().resolution()) && map_->map().resolution() > 0.0f &&
                          map_->map().data().size() ==
                              static_cast<std::uint64_t>(map_->map().width()) * map_->map().height())) &&
                        (!has_seq || map_->map_seq() != last_seq)) {
                        outgoing = *map_;
                        // Pose and zones have independent streams. A map
                        // revision must not replay stale copies of either.
                        outgoing.clear_robotpose();
                        outgoing.clear_zone_map();
                        outgoing.clear_zone_seq();
                        outgoing.clear_plan();
                        outgoing.clear_local_plan();
                        outgoing.clear_plan_seq();
                        last_seq = outgoing.map_seq();
                        has_seq = true;
                        changed = true;
                    }
                }
                const auto now = Clock::now();
                if (!changed && now < next_heartbeat) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(idle_sleep_ms));
                    continue;
                }
                // Idle streams must also notice a server-side session reset.
                // Empty messages acknowledge liveness without changing the map.
                next_heartbeat = now + heartbeat_interval;
                if (!stream.Write(outgoing) || !stream.Read(&request)) {
                    break;  // Return to retry policy instead of spinning.
                }
            }
        }
    );
}

grpc::Status grpcClient::PoseStream()
{
    return runStreamWithRetry<grpc::ClientReaderWriter<map_service::PoseState, map_service::PoseRequest>>(
        "PoseStream",
        stoppedStream,
        retryDelayMilliseconds,
        retryConnect,
        [this](grpc::ClientContext &context) { return registerStreamContext(context); },
        [this](grpc::ClientContext &context) { unregisterStreamContext(context); },
        [this](grpc::ClientContext &context) {
            {
                std::lock_guard<std::mutex> lock(*muMap);
                if (!map_) {
                    return std::shared_ptr<grpc::ClientReaderWriter<map_service::PoseState, map_service::PoseRequest>>(nullptr);
                }
            }
            const auto call_stub = stub();
            return streamHoldingStub(call_stub, call_stub->PoseStream(&context));
        },
        [this](grpc::ClientReaderWriter<map_service::PoseState, map_service::PoseRequest> &stream, grpc::ClientContext &) {
            map_service::PoseRequest request;
            map_service::PoseState state;
            map_service::Pose last_pose;
            bool has_pose = false;
            std::uint64_t last_plan_seq = 0;
            bool has_plan_seq = false;
            using Clock = std::chrono::steady_clock;
            constexpr auto heartbeat_interval = std::chrono::milliseconds(500);
            auto next_heartbeat = Clock::now();
            const int idle_sleep_ms = 10;

            while (!stoppedStream)
            {
                bool changed = false;
                // Paths ride along only when they changed (~1 Hz replans),
                // never with every pose update.
                state.clear_plan();
                state.clear_local_plan();
                state.clear_plan_seq();
                {
                    std::unique_lock<std::mutex> lock(*muMap);
                    // Do not emit a fabricated zero pose before the first
                    // odometry sample. Reconnect still sends the first real pose.
                    if (map_ && map_->has_robotpose()) {
                        *state.mutable_pose() = map_->robotpose();
                        if (!has_pose || !poseEquals(state.pose(), last_pose)) {
                            last_pose = state.pose();
                            has_pose = true;
                            changed = true;
                        }
                    }
                    // Both paths together; an empty present plan clears the
                    // operator's line. A new stream resends the current state.
                    if (map_ && map_->has_plan() &&
                        (!has_plan_seq || map_->plan_seq() != last_plan_seq)) {
                        *state.mutable_plan() = map_->plan();
                        *state.mutable_local_plan() = map_->local_plan();
                        state.set_plan_seq(map_->plan_seq());
                        last_plan_seq = map_->plan_seq();
                        has_plan_seq = true;
                        changed = true;
                    }
                }
                const auto now = Clock::now();
                if (!changed && now < next_heartbeat) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(idle_sleep_ms));
                    continue;
                }
                if (!changed) state.Clear();
                next_heartbeat = now + heartbeat_interval;
                if (!stream.Write(state) || !stream.Read(&request)) {
                    break;
                }
            }
        }
    );
}

grpc::Status grpcClient::ZoneStream()
{
    return runStreamWithRetry<grpc::ClientReaderWriter<map_service::ZoneState, map_service::ZoneRequest>>(
        "ZoneStream",
        stoppedStream,
        retryDelayMilliseconds,
        retryConnect,
        [this](grpc::ClientContext &context) { return registerStreamContext(context); },
        [this](grpc::ClientContext &context) { unregisterStreamContext(context); },
        [this](grpc::ClientContext &context) {
            {
                std::lock_guard<std::mutex> lock(*muMap);
                if (!map_) {
                    return std::shared_ptr<grpc::ClientReaderWriter<map_service::ZoneState, map_service::ZoneRequest>>(nullptr);
                }
            }
            const auto call_stub = stub();
            return streamHoldingStub(call_stub, call_stub->ZoneStream(&context));
        },
        [this](grpc::ClientReaderWriter<map_service::ZoneState, map_service::ZoneRequest> &stream, grpc::ClientContext &) {
            map_service::ZoneRequest request;
            map_service::ZoneState state;
            std::uint64_t last_seq = 0;
            bool has_seq = false;
            using Clock = std::chrono::steady_clock;
            constexpr auto heartbeat_interval = std::chrono::milliseconds(500);
            auto next_heartbeat = Clock::now();
            const int idle_sleep_ms = 10;

            while (!stoppedStream)
            {
                bool changed = false;
                {
                    // Bind the zone payload to the very sequence we observed.
                    // Never perform RPC I/O with the map mutex held.
                    std::lock_guard<std::mutex> lock(*muMap);
                    if (map_ && map_->has_zone_map() &&
                        (!has_seq || map_->zone_seq() != last_seq)) {
                        *state.mutable_zone_map() = map_->zone_map();
                        state.set_zone_seq(map_->zone_seq());
                        last_seq = map_->zone_seq();
                        has_seq = true;
                        changed = true;
                    }
                }
                const auto now = Clock::now();
                if (!changed && now < next_heartbeat) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(idle_sleep_ms));
                    continue;
                }
                if (!changed) state.Clear();
                next_heartbeat = now + heartbeat_interval;
                if (!stream.Write(state) || !stream.Read(&request)) {
                    break;
                }
            }
        }
    );
}
