// DDS 桥接器：stdin 每行一条 rt/arm_Command JSON 指令，stdout 输出 rt/arm_Feedback 反馈。
// 供 web/server.py --real 模式使用。
// 用法: dds_bridge [网卡名]
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <iostream>
#include <string>
#include "msg/ArmString_.hpp"

#define CMD_TOPIC "rt/arm_Command"
#define FB_TOPIC "rt/arm_Feedback"

using namespace unitree::robot;

static void FeedbackHandler(const void* msg)
{
    const auto* pm = (const unitree_arm::msg::dds_::ArmString_*)msg;
    std::cout << pm->data_() << std::endl;
}

int main(int argc, char* argv[])
{
    if (argc > 1)
        ChannelFactory::Instance()->Init(0, argv[1]);
    else
        ChannelFactory::Instance()->Init(0);

    ChannelPublisher<unitree_arm::msg::dds_::ArmString_> publisher(CMD_TOPIC);
    publisher.InitChannel();

    ChannelSubscriber<unitree_arm::msg::dds_::ArmString_> subscriber(FB_TOPIC);
    subscriber.InitChannel(FeedbackHandler);

    std::string line;
    while (std::getline(std::cin, line))
    {
        if (line.empty()) continue;
        unitree_arm::msg::dds_::ArmString_ msg{};
        msg.data_() = line;
        publisher.Write(msg);
    }
    return 0;
}
