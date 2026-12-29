// Go2 前置相机桥：按“JPG1 + 大端长度 + JPEG 字节”把画面写到 stdout。
// 供 web/server.py 录制训练数据。日志走 stderr，避免污染二进制帧。
// 用法: go2_camera_bridge [网卡名]
#include <unitree/robot/go2/video/video_client.hpp>

#include <cstdint>
#include <cstdio>
#include <iostream>
#include <unistd.h>
#include <vector>

using unitree::robot::ChannelFactory;
using unitree::robot::go2::VideoClient;

static bool write_frame(const std::vector<uint8_t>& jpeg)
{
    const uint32_t n = static_cast<uint32_t>(jpeg.size());
    unsigned char header[8] = {
        'J', 'P', 'G', '1',
        static_cast<unsigned char>((n >> 24) & 0xFF),
        static_cast<unsigned char>((n >> 16) & 0xFF),
        static_cast<unsigned char>((n >> 8) & 0xFF),
        static_cast<unsigned char>(n & 0xFF),
    };
    if (std::fwrite(header, 1, 8, stdout) != 8)
        return false;
    if (n > 0 && std::fwrite(jpeg.data(), 1, n, stdout) != n)
        return false;
    return std::fflush(stdout) == 0;
}

int main(int argc, char* argv[])
{
    if (argc > 1)
        ChannelFactory::Instance()->Init(0, argv[1]);
    else
        ChannelFactory::Instance()->Init(0);

    VideoClient client;
    client.SetTimeout(1.0f);
    client.Init();

    std::vector<uint8_t> image;
    while (true)
    {
        image.clear();
        const int32_t ret = client.GetImageSample(image);
        if (ret == 0 && !image.empty())
        {
            if (!write_frame(image))
                break;
        }
        else
        {
            std::cerr << "[go2_camera_bridge] GetImageSample failed: " << ret << std::endl;
        }
        usleep(50000);
    }
    return 0;
}
