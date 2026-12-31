// Go2 高层运控桥：stdin 每行一条 {"type":"dog","cmd":"...","args":{...}}，
// stdout 输出 ack / state JSON。供 web/server.py --real 模式使用。
// 用法: go2_sport_bridge [网卡名]
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>

#define TOPIC_HIGHSTATE "rt/sportmodestate"
#define TOPIC_LOWSTATE "rt/lowstate"
#define TOPIC_LF_LOWSTATE "rt/lf/lowstate"

using namespace unitree::robot;

static std::mutex g_out_mu;
static auto g_last_state = std::chrono::steady_clock::now() - std::chrono::seconds(1);
static std::atomic<int> g_soc{-1};
static std::atomic<int> g_power_mv{-1};

static void emit(const std::string& line)
{
    std::lock_guard<std::mutex> lock(g_out_mu);
    std::cout << line << std::endl;
}

static const char* mode_name(uint32_t code)
{
    switch (code)
    {
    case 100: return "灵动";
    case 1001: return "阻尼";
    case 1002: return "站立锁定";
    case 1004:
    case 2006: return "蹲下";
    case 1006: return "特技动作";
    case 1007: return "坐下";
    case 1008: return "前跳";
    case 1009: return "扑人";
    case 1013: return "平衡站立";
    case 1015: return "常规行走";
    case 1016: return "常规跑步";
    case 1017: return "常规续航";
    case 1091: return "摆姿势";
    case 2007: return "闪避";
    case 2008: return "并腿跑";
    case 2009: return "跳跃跑";
    case 2010: return "经典";
    case 2011: return "倒立";
    case 2012: return "前空翻";
    case 2013: return "后空翻";
    case 2014: return "左空翻";
    case 2016: return "交叉步";
    case 2017: return "直立";
    case 2019: return "牵引";
    default: return "未知";
    }
}

static void LowStateHandler(const void* message)
{
    const auto& state = *static_cast<const unitree_go::msg::dds_::LowState_*>(message);
    g_soc.store(static_cast<int>(state.bms_state().soc()));
    g_power_mv.store(static_cast<int>(state.power_v() * 1000.0f + 0.5f));
}

static void HighStateHandler(const void* message)
{
    auto now = std::chrono::steady_clock::now();
    if (now - g_last_state < std::chrono::milliseconds(100))
        return;
    g_last_state = now;

    const auto& state = *static_cast<const unitree_go::msg::dds_::SportModeState_*>(message);
    const uint32_t code = state.error_code();
    const auto& pos = state.position();
    const auto& vel = state.velocity();
    const auto& rpy = state.imu_state().rpy();
    const int soc = g_soc.load();
    const int power_mv = g_power_mv.load();

    char buf[896];
    std::snprintf(buf, sizeof(buf),
                  "{\"type\":\"dog\",\"event\":\"state\",\"mode\":%u,\"mode_name\":\"%s\","
                  "\"velocity\":[%.3f,%.3f,%.3f],\"position\":[%.3f,%.3f,%.3f],"
                  "\"rpy\":[%.3f,%.3f,%.3f],\"body_height\":%.3f,"
                  "\"battery\":%d,\"power_v\":%.2f}",
                  code, mode_name(code),
                  vel[0], vel[1], state.yaw_speed(),
                  pos[0], pos[1], pos[2],
                  rpy[0], rpy[1], rpy[2],
                  state.body_height(),
                  soc,
                  power_mv < 0 ? -1.0 : power_mv / 1000.0);
    emit(buf);
}

static std::string json_string_field(const std::string& s, const char* key)
{
    const std::string pat = std::string("\"") + key + "\"";
    auto p = s.find(pat);
    if (p == std::string::npos)
        return "";
    p = s.find(':', p + pat.size());
    if (p == std::string::npos)
        return "";
    p = s.find('"', p + 1);
    if (p == std::string::npos)
        return "";
    auto q = s.find('"', p + 1);
    if (q == std::string::npos)
        return "";
    return s.substr(p + 1, q - p - 1);
}

static bool json_number_field(const std::string& s, const char* key, double& out)
{
    const std::string pat = std::string("\"") + key + "\"";
    auto p = s.find(pat);
    if (p == std::string::npos)
        return false;
    p = s.find(':', p + pat.size());
    if (p == std::string::npos)
        return false;
    try
    {
        out = std::stod(s.substr(p + 1));
        return true;
    }
    catch (...)
    {
        return false;
    }
}

static bool json_bool_field(const std::string& s, const char* key, bool default_val)
{
    const std::string pat = std::string("\"") + key + "\"";
    auto p = s.find(pat);
    if (p == std::string::npos)
        return default_val;
    p = s.find(':', p + pat.size());
    if (p == std::string::npos)
        return default_val;
    auto rest = s.substr(p + 1);
    if (rest.find("false") != std::string::npos &&
        rest.find("false") < rest.find("true"))
        return false;
    if (rest.find("true") != std::string::npos)
        return true;
    return default_val;
}

static void ack(const std::string& cmd, int32_t ret)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "{\"type\":\"dog\",\"event\":\"ack\",\"cmd\":\"%s\",\"ok\":%s,\"code\":%d}",
                  cmd.c_str(), ret == 0 ? "true" : "false", ret);
    emit(buf);
}

int main(int argc, char* argv[])
{
    if (argc > 1)
        ChannelFactory::Instance()->Init(0, argv[1]);
    else
        ChannelFactory::Instance()->Init(0);

    unitree::robot::go2::SportClient sport;
    sport.SetTimeout(10.0f);
    sport.Init();

    ChannelSubscriber<unitree_go::msg::dds_::SportModeState_> suber(TOPIC_HIGHSTATE);
    suber.InitChannel(HighStateHandler);
    ChannelSubscriber<unitree_go::msg::dds_::LowState_> low_suber(TOPIC_LOWSTATE);
    low_suber.InitChannel(LowStateHandler);
    ChannelSubscriber<unitree_go::msg::dds_::LowState_> lf_low_suber(TOPIC_LF_LOWSTATE);
    lf_low_suber.InitChannel(LowStateHandler);

    std::cerr << "[go2_sport_bridge] ready" << std::endl;

    std::string line;
    while (std::getline(std::cin, line))
    {
        if (line.empty())
            continue;
        const std::string cmd = json_string_field(line, "cmd");
        if (cmd.empty())
        {
            emit("{\"type\":\"dog\",\"event\":\"error\",\"message\":\"缺少 cmd\"}");
            continue;
        }

        int32_t ret = -1;
        if (cmd == "Damp")
            ret = sport.Damp();
        else if (cmd == "BalanceStand")
            ret = sport.BalanceStand();
        else if (cmd == "StopMove")
            ret = sport.StopMove();
        else if (cmd == "StandUp")
            ret = sport.StandUp();
        else if (cmd == "StandDown")
            ret = sport.StandDown();
        else if (cmd == "RecoveryStand")
            ret = sport.RecoveryStand();
        else if (cmd == "Sit")
            ret = sport.Sit();
        else if (cmd == "RiseSit")
            ret = sport.RiseSit();
        else if (cmd == "Hello")
            ret = sport.Hello();
        else if (cmd == "Stretch")
            ret = sport.Stretch();
        else if (cmd == "Content")
            ret = sport.Content();
        else if (cmd == "Heart")
            ret = sport.Heart();
        else if (cmd == "Scrape")
            ret = sport.Scrape();
        else if (cmd == "FrontFlip")
            ret = sport.FrontFlip();
        else if (cmd == "FrontJump")
            ret = sport.FrontJump();
        else if (cmd == "FrontPounce")
            ret = sport.FrontPounce();
        else if (cmd == "Dance1")
            ret = sport.Dance1();
        else if (cmd == "Dance2")
            ret = sport.Dance2();
        else if (cmd == "LeftFlip")
            ret = sport.LeftFlip();
        else if (cmd == "BackFlip")
            ret = sport.BackFlip();
        else if (cmd == "FreeWalk")
            ret = sport.FreeWalk();
        else if (cmd == "StaticWalk")
            ret = sport.StaticWalk();
        else if (cmd == "TrotRun")
            ret = sport.TrotRun();
        else if (cmd == "EconomicGait")
            ret = sport.EconomicGait();
        else if (cmd == "Move")
        {
            double vx = 0, vy = 0, vyaw = 0;
            json_number_field(line, "vx", vx);
            json_number_field(line, "vy", vy);
            json_number_field(line, "vyaw", vyaw);
            ret = sport.Move(static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vyaw));
        }
        else if (cmd == "Euler")
        {
            double roll = 0, pitch = 0, yaw = 0;
            json_number_field(line, "roll", roll);
            json_number_field(line, "pitch", pitch);
            json_number_field(line, "yaw", yaw);
            ret = sport.Euler(static_cast<float>(roll), static_cast<float>(pitch), static_cast<float>(yaw));
        }
        else if (cmd == "SpeedLevel")
        {
            double level = 0;
            json_number_field(line, "level", level);
            ret = sport.SpeedLevel(static_cast<int>(level));
        }
        else if (cmd == "Pose")
            ret = sport.Pose(json_bool_field(line, "flag", true));
        else if (cmd == "HandStand")
            ret = sport.HandStand(json_bool_field(line, "flag", true));
        else if (cmd == "FreeBound")
            ret = sport.FreeBound(json_bool_field(line, "flag", true));
        else if (cmd == "FreeJump")
            ret = sport.FreeJump(json_bool_field(line, "flag", true));
        else if (cmd == "FreeAvoid")
            ret = sport.FreeAvoid(json_bool_field(line, "flag", true));
        else if (cmd == "ClassicWalk")
            ret = sport.ClassicWalk(json_bool_field(line, "flag", true));
        else if (cmd == "WalkUpright")
            ret = sport.WalkUpright(json_bool_field(line, "flag", true));
        else if (cmd == "CrossStep")
            ret = sport.CrossStep(json_bool_field(line, "flag", true));
        else
        {
            emit(std::string("{\"type\":\"dog\",\"event\":\"error\",\"message\":\"未知指令: ") + cmd + "\"}");
            continue;
        }
        ack(cmd, ret);
    }
    return 0;
}
