// ****************************************************************************
// AFSIMRL - 极简 JSON 工具（M1.0）
//
// 只服务于 wsf_rl_bridge 的线协议，不追求通用性：
//   · JsonWriter：拼装扁平 JSON（对象/数组/数值/字符串），用于 HELLO / OBS / ERR；
//   · 解析：只支持从 ACT 帧里提取 "cmd" 字符串与 "action" 整数数组。
//
// 之所以不引入第三方库：插件必须保持"零额外依赖"，避免和引擎的 CRT/STL 冲突。
// ****************************************************************************
#ifndef RL_JSONLITE_HPP
#define RL_JSONLITE_HPP

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace rl
{
// ---------------------------------------------------------------------------
//! 扁平 JSON 写入器（数组元素用 AppendNumber/AppendString 依次追加）
// ---------------------------------------------------------------------------
class JsonWriter
{
public:
   JsonWriter() { mBuffer.reserve(512); }

   std::string& Str() { return mBuffer; }
   const std::string& Str() const { return mBuffer; }

   void BeginObject() { mBuffer += '{'; mNeedComma = false; }
   void EndObject() { mBuffer += '}'; mNeedComma = true; }
   void BeginArray() { mBuffer += '['; mNeedComma = false; }
   void EndArray() { mBuffer += ']'; mNeedComma = true; }

   void Key(const char* aKey)
   {
      Separator();
      mBuffer += '"';
      mBuffer += aKey;
      mBuffer += "\":";
      mNeedComma = false;
   }

   void String(const std::string& aValue)
   {
      Separator();
      mBuffer += '"';
      mBuffer += aValue;
      mBuffer += '"';
      mNeedComma = true;
   }

   void Number(double aValue, int aDecimals = 6)
   {
      Separator();
      char text[64];
      std::snprintf(text, sizeof(text), "%.*f", aDecimals, aValue);
      mBuffer += Normalize(text);
      mNeedComma = true;
   }

   void Int(long long aValue)
   {
      Separator();
      char text[32];
      std::snprintf(text, sizeof(text), "%lld", aValue);
      mBuffer += text;
      mNeedComma = true;
   }

   void Bool(bool aValue)
   {
      Separator();
      mBuffer += (aValue ? "true" : "false");
      mNeedComma = true;
   }

   void Null()
   {
      Separator();
      mBuffer += "null";
      mNeedComma = true;
   }

   void Field(const char* aKey, double aValue, int aDecimals = 6) { Key(aKey); Number(aValue, aDecimals); }
   void Field(const char* aKey, int aValue) { Key(aKey); Int(aValue); }
   void Field(const char* aKey, bool aValue) { Key(aKey); Bool(aValue); }
   void Field(const char* aKey, const char* aValue) { Key(aKey); String(aValue ? aValue : ""); }
   void Field(const char* aKey, const std::string& aValue) { Key(aKey); String(aValue); }

   //! 数值数组
   void NumberArray(const char* aKey, const double* aValues, int aCount, int aDecimals = 6)
   {
      Key(aKey);
      BeginArray();
      for (int i = 0; i < aCount; ++i)
      {
         Number(aValues[i], aDecimals);
      }
      EndArray();
   }

   void IntArray(const char* aKey, const std::vector<int>& aValues)
   {
      Key(aKey);
      BeginArray();
      for (size_t i = 0; i < aValues.size(); ++i)
      {
         Int(aValues[i]);
      }
      EndArray();
   }

private:
   void Separator()
   {
      if (mNeedComma)
      {
         mBuffer += ',';
      }
   }

   //! 处理 -0.000000 / nan / inf
   static std::string Normalize(const char* aText)
   {
      std::string text(aText);
      if ((text == "-0.000000") || (text.find("nan") != std::string::npos) ||
          (text.find("inf") != std::string::npos))
      {
         text = "0.0";
      }
      return text;
   }

   std::string mBuffer;
   bool        mNeedComma = false;
};

// ---------------------------------------------------------------------------
//! ACT 帧解析：只提取 cmd 与 action 数组
// ---------------------------------------------------------------------------
struct ActCommand
{
   std::string      mCmd = "STEP";   //!< "STEP" / "TERMINATE"
   int              mStepIdx = -1;
   std::vector<int> mAction;
};

//! 在 JSON 文本中查找 "key": 之后的原始片段
inline std::string FindRawValue(const std::string& aJson, const std::string& aKey)
{
   const std::string pattern = "\"" + aKey + "\"";
   size_t            pos     = aJson.find(pattern);
   if (pos == std::string::npos)
   {
      return std::string();
   }
   pos = aJson.find(':', pos + pattern.size());
   if (pos == std::string::npos)
   {
      return std::string();
   }
   ++pos;
   while ((pos < aJson.size()) && (aJson[pos] == ' '))
   {
      ++pos;
   }
   return aJson.substr(pos);
}

inline bool ParseAct(const std::string& aJson, ActCommand& aOut)
{
   const std::string cmdRaw = FindRawValue(aJson, "cmd");
   if (cmdRaw.size() >= 2 && cmdRaw[0] == '"')
   {
      const size_t endPos = cmdRaw.find('"', 1);
      if (endPos != std::string::npos)
      {
         aOut.mCmd = cmdRaw.substr(1, endPos - 1);
      }
   }

   const std::string stepRaw = FindRawValue(aJson, "step_idx");
   if (!stepRaw.empty())
   {
      aOut.mStepIdx = std::atoi(stepRaw.c_str());
   }

   const std::string actionRaw = FindRawValue(aJson, "action");
   if (!actionRaw.empty() && (actionRaw[0] == '['))
   {
      aOut.mAction.clear();
      size_t pos = 1;
      while ((pos < actionRaw.size()) && (actionRaw[pos] != ']'))
      {
         if ((actionRaw[pos] == '-') || ((actionRaw[pos] >= '0') && (actionRaw[pos] <= '9')))
         {
            char*       endPtr = nullptr;
            const long  value  = std::strtol(actionRaw.c_str() + pos, &endPtr, 10);
            aOut.mAction.push_back(static_cast<int>(value));
            pos = static_cast<size_t>(endPtr - actionRaw.c_str());
         }
         else
         {
            ++pos;
         }
      }
   }

   return true;
}
} // namespace rl

#endif // RL_JSONLITE_HPP
