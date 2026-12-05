#include "sys_log.h"
#include <atomic>
#include <cassert>
#include <set>
#include <thread>

static std::atomic<uint32_t> ticks{3000};
uint32_t millis() { return ticks++; }

static JsonDocument saved() {
    JsonDocument d;
    assert(!sys_log_get_persistent(d.to<JsonArray>()));
    return d;
}

int main(int argc, char** argv) {
    assert(argc == 2);
    std::string op = argv[1];
    if (op == "unmounted") {
        sys_log_load_persistent(false, 1);
        JsonDocument d;
        assert(sys_log_get_persistent(d.to<JsonArray>()) && d.size() == 0);
        return 0;
    }
    if (op == "first") sys_log(LOG_WARN, "early warning");
    sys_log_load_persistent(true, op == "first" ? 1 : 2);
    if (op == "first") {
        sys_log_event("Sleep session started");
        for (int i = 0; i < 4; ++i) sys_log(LOG_ERROR, "bad \"probe\"\n");
        for (int i = 0; i < 60; ++i) sys_log(LOG_INFO, "live only %d", i);
        auto d = saved();
        assert(d.size() == 5 && d[0]["legacy"] == true && d[1]["b"] == 9);
        assert(d[2]["m"] == "early warning" && d[3]["m"] == "Sleep session started");
        assert(d[4]["b"] == 1 && d[4]["m"] == "bad \"probe\"\n");
        String page;
        assert(sys_log_get_json(0, page) == 50);
        assert(!deserializeJson(d, page) && d["logs"].size() == 50 && d["next"] == 50);
        assert(sys_log_get_json(50, page) == 66);
        assert(!deserializeJson(d, page) && d["logs"][15]["m"] == "live only 59");
        assert(sys_log_get_json(120, page) == 50); // A browser still has a cursor from an older boot.
    } else if (op == "second") {
        auto d = saved();
        assert(d.size() == 5 && d[4]["b"] == 1);
        sys_log_event("restarted");
        d = saved();
        assert(d.size() == 6 && d[5]["b"] == 2);
        auto writer = [](int task) {
            for (int i = 0; i < 60; ++i) sys_log(LOG_WARN, "task %d event %d", task, i);
        };
        std::thread other(writer, 1);
        writer(2);
        other.join();
        d = saved();
        assert(d.size() == 50);
        std::set<std::string> messages;
        for (auto row : d.as<JsonArray>()) {
            assert(row["b"] == 2 && !row["legacy"]);
            messages.insert(row["m"].as<std::string>());
        }
        assert(messages.size() == 50);
        JsonDocument report;
        assert(!sys_log_get_persistent(report.to<JsonArray>(), true) && report.size() == 52);
        assert(report[0]["legacy"] == true && report[1]["b"] == 9);
    } else if (op == "damaged") {
        JsonDocument d;
        assert(sys_log_get_persistent(d.to<JsonArray>()) && d.size() == 49);
        assert(sys_log_clear_persistent() && saved().size() == 0);
        sys_log_event("new event after clear");
        assert(saved()[0]["m"] == "new event after clear");
    } else assert(false);
}
