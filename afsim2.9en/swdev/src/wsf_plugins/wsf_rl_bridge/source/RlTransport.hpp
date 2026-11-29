// ****************************************************************************
// AFSIMRL - 控制通道传输抽象（M1.0）
//
// 设计要点（对应 Doc/AFSIM强化学习环境建设规划.md §6.2）：
//   · ITransport 抽象：当前仅本地 TCP 实现；M2 可无缝替换为共享内存后端；
//   · 帧格式：[4 字节 uint32 大端长度][UTF-8 JSON]；
//   · 阻塞式收发 + 超时，避免仿真挂死。
// ****************************************************************************
#ifndef RL_TRANSPORT_HPP
#define RL_TRANSPORT_HPP

#include <string>

namespace rl
{
class ITransport
{
public:
   virtual ~ITransport() = default;

   virtual bool Connect(const std::string& aHost, int aPort, std::string& aError) = 0;
   virtual void Close()                                                          = 0;
   virtual bool SendFrame(const std::string& aJson, std::string& aError)          = 0;
   virtual bool RecvFrame(std::string& aJson, std::string& aError)                = 0;
   virtual bool IsConnected() const                                              = 0;
};

//! 本地 TCP 客户端（插件主动连接 Python 侧监听的端口）
class TcpClientTransport : public ITransport
{
public:
   TcpClientTransport() = default;
   ~TcpClientTransport() override { Close(); }

   bool Connect(const std::string& aHost, int aPort, std::string& aError) override;
   void Close() override;
   bool SendFrame(const std::string& aJson, std::string& aError) override;
   bool RecvFrame(std::string& aJson, std::string& aError) override;
   bool IsConnected() const override { return mSocket >= 0; }

private:
   bool SendAll(const char* aData, int aLength, std::string& aError);
   bool RecvAll(char* aData, int aLength, std::string& aError);

   long long mSocket = -1;
};
} // namespace rl

#endif // RL_TRANSPORT_HPP
