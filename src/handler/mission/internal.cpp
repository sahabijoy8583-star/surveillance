#include <Drishti/handler/mission/internal.hpp>

using namespace mavsdk;

DaemonContext& get_context() {
    static DaemonContext s_ctx;
    return s_ctx;
}

void post_command(const MissionCommand& cmd) {
    auto& ctx = get_context();
    {
        std::lock_guard<std::mutex> lk(ctx.cmd_mutex);
        ctx.cmd_queue.push(cmd);
    }
    ctx.cmd_cv.notify_one();
}
