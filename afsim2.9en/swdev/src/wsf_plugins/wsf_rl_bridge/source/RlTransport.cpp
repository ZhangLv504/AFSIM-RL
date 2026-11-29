// ****************************************************************************
// AFSIMRL - TCP 客户端传输实现（Windows Winsock）
// ****************************************************************************
#include "RlTransport.hpp"

#include <cstdio>
#include <cstring>
#include <string>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#endif

namespace rl
{
namespace
{
const int cRECV_TIMEOUT_MS = 10000; //!< 单步接收超时（规划 §6.2：默认 10 s）

#ifdef _WIN32
bool InitWinsock(std::string& aError)
{
   static bool isInitialized = false;
   if (!isInitialized)
   {
      WSADATA data;
      if (::WSAStartup(MAKEWORD(2, 2), &data) != 0)
      {
         aError = "WSAStartup failed";
         return false;
      }
      isInitialized = true;
   }
   return true;
}

std::string LastSocketError(const char* aPrefix)
{
   char   text[128];
   std::snprintf(text, sizeof(text), "%s (WSA error %d)", aPrefix, ::WSAGetLastError());
   return std::string(text);
}
#endif
} // namespace

// ----------------------------------------------------------------------------
bool TcpClientTransport::Connect(const std::string& aHost, int aPort, std::string& aError)
{
#ifdef _WIN32
   if (!InitWinsock(aError))
   {
      return false;
   }

   Close();

   SOCKET sock = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
   if (sock == INVALID_SOCKET)
   {
      aError = LastSocketError("socket() failed");
      return false;
   }

   sockaddr_in address;
   std::memset(&address, 0, sizeof(address));
   address.sin_family = AF_INET;
   address.sin_port   = ::htons(static_cast<unsigned short>(aPort));
   if (::inet_pton(AF_INET, aHost.c_str(), &address.sin_addr) != 1)
   {
      aError = "invalid host: " + aHost;
      ::closesocket(sock);
      return false;
   }

   if (::connect(sock, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == SOCKET_ERROR)
   {
      aError = LastSocketError("connect() failed");
      ::closesocket(sock);
      return false;
   }

   // 关键：关闭 Nagle，降低单步 RTT
   BOOL noDelay = TRUE;
   ::setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&noDelay), sizeof(noDelay));

   DWORD timeout = cRECV_TIMEOUT_MS;
   ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
   ::setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));

   mSocket = static_cast<long long>(sock);
   return true;
#else
   (void)aHost;
   (void)aPort;
   aError = "TCP transport is only implemented for Windows";
   return false;
#endif
}

// ----------------------------------------------------------------------------
void TcpClientTransport::Close()
{
#ifdef _WIN32
   if (mSocket >= 0)
   {
      ::closesocket(static_cast<SOCKET>(mSocket));
   }
#endif
   mSocket = -1;
}

// ----------------------------------------------------------------------------
bool TcpClientTransport::SendAll(const char* aData, int aLength, std::string& aError)
{
#ifdef _WIN32
   if (!IsConnected())
   {
      aError = "not connected";
      return false;
   }
   int offset = 0;
   while (offset < aLength)
   {
      const int sent = ::send(static_cast<SOCKET>(mSocket), aData + offset, aLength - offset, 0);
      if (sent <= 0)
      {
         aError = LastSocketError("send() failed");
         Close();
         return false;
      }
      offset += sent;
   }
   return true;
#else
   (void)aData;
   (void)aLength;
   aError = "unsupported";
   return false;
#endif
}

// ----------------------------------------------------------------------------
bool TcpClientTransport::RecvAll(char* aData, int aLength, std::string& aError)
{
#ifdef _WIN32
   if (!IsConnected())
   {
      aError = "not connected";
      return false;
   }
   int offset = 0;
   while (offset < aLength)
   {
      const int received = ::recv(static_cast<SOCKET>(mSocket), aData + offset, aLength - offset, 0);
      if (received == 0)
      {
         aError = "peer closed connection";
         Close();
         return false;
      }
      if (received < 0)
      {
         aError = LastSocketError("recv() failed");
         Close();
         return false;
      }
      offset += received;
   }
   return true;
#else
   (void)aData;
   (void)aLength;
   aError = "unsupported";
   return false;
#endif
}

// ----------------------------------------------------------------------------
bool TcpClientTransport::SendFrame(const std::string& aJson, std::string& aError)
{
   const unsigned int length = static_cast<unsigned int>(aJson.size());
   char               header[4];
   header[0] = static_cast<char>((length >> 24) & 0xFF);
   header[1] = static_cast<char>((length >> 16) & 0xFF);
   header[2] = static_cast<char>((length >> 8) & 0xFF);
   header[3] = static_cast<char>(length & 0xFF);

   if (!SendAll(header, 4, aError))
   {
      return false;
   }
   if (length > 0)
   {
      return SendAll(aJson.data(), static_cast<int>(length), aError);
   }
   return true;
}

// ----------------------------------------------------------------------------
bool TcpClientTransport::RecvFrame(std::string& aJson, std::string& aError)
{
   char header[4];
   if (!RecvAll(header, 4, aError))
   {
      return false;
   }
   // 长度前缀使用大端序，保证跨语言一致
   const unsigned int length = (static_cast<unsigned int>(static_cast<unsigned char>(header[0])) << 24) |
                               (static_cast<unsigned int>(static_cast<unsigned char>(header[1])) << 16) |
                               (static_cast<unsigned int>(static_cast<unsigned char>(header[2])) << 8) |
                               static_cast<unsigned int>(static_cast<unsigned char>(header[3]));

   if (length == 0 || length > (16u * 1024u * 1024u))
   {
      aError = "invalid frame length";
      Close();
      return false;
   }

   aJson.assign(length, '\0');
   if (!RecvAll(&aJson[0], static_cast<int>(length), aError))
   {
      return false;
   }
   return true;
}
} // namespace rl
