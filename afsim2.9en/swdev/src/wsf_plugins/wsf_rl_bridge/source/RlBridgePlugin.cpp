// ****************************************************************************
// AFSIMRL - M1.1 Step 级控制桥 (wsf_rl_bridge)
//
// 目的：验证 AFSIM 2.9 C++ 扩展机制可以
//   1) 通过 WSF_PLUGIN_PATH 被 mission.exe 成功加载；
//   2) 触发 WsfSimulationExtension::AddedToSimulation()；
//   3) 以固定周期 Δt 调度 WsfEvent（RlStepEvent）；
//   4) 读取平台位姿并下发 TurnToHeading / GoToAltitude / GoToSpeed 指令；
//   5) 通过 WsfSimulation::RequestTermination() 结束仿真。
//
// 保留 M0 被动探针路径，并实现 M1 同步 TCP 协议、观测、掩码、动作与事件。
// ****************************************************************************

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include "JsonLite.hpp"
#include "RlTransport.hpp"
#include "UtEntity.hpp"
#include "UtInput.hpp"
#include "UtMemory.hpp"

#include "WsfApplication.hpp"
#include "WsfApplicationExtension.hpp"
#include "WsfEvent.hpp"
#include "WsfFuel.hpp"
#include "WsfMover.hpp"
#include "WsfPath.hpp"
#include "WsfPlatform.hpp"
#include "WsfPlugin.hpp"
#include "WsfScenario.hpp"
#include "WsfScenarioExtension.hpp"
#include "WsfSensor.hpp"
#include "WsfSimulation.hpp"
#include "WsfSimulationExtension.hpp"
#include "WsfPlatformObserver.hpp"
#include "WsfTrack.hpp"
#include "WsfTrackList.hpp"
#include "WsfWeapon.hpp"
#include "WsfWeaponEngagement.hpp"
#include "WsfWeaponEffects.hpp"
#include "WsfWeaponObserver.hpp"

namespace
{
const char* const  cEXTENSION = "rl_bridge";
const double       cDEG       = 3.14159265358979323846 / 180.0;

// ****************************************************************************
//! 探针参数（可由场景输入块覆盖，也可由环境变量覆盖，便于脚本化回归）
// ****************************************************************************
struct InputData
{
   double      mStepInterval = 1.0;   //!< 决策周期 Δt（秒）
   std::string mPlatform     = "BLUE1"; //!< 被控平台名
   std::string mTarget       = "RED1";  //!< 目标平台名
   int         mMaxSteps     = 0;     //!< 最大步数，0 表示不限制
   bool        mTerminate    = false; //!< 达到最大步数后是否终止仿真

   // M0.5：传感器 / 武器探针
   std::string mSensorName   = "";    //!< 传感器组件名（空表示不探测）
   std::string mWeaponName   = "";    //!< 武器组件名（空表示不探测）
   int         mSensorOffStep = 0;    //!< 在该步关闭传感器（0 表示不关）
   int         mFireStep      = 0;    //!< 在该步尝试发射（0 表示不发射）

   // M1.0：控制通道
   int         mPort          = 0;    //!< 本地 TCP 端口（0 = 纯被动探针模式）
   std::string mHost          = "127.0.0.1";

   // M1.3：告警源
   std::string mEsmName       = "";   //!< RWR/ESM 组件名（空表示无被动告警）

   // M1.2：对手简化规则（L1 占位）
   std::string mOpponentPlatform     = "";      //!< 对手平台名（空则用 mTarget）
   std::string mOpponentWeapon       = "";      //!< 对手武器组件名（空表示对手不开火）
   double      mOpponentFireRange    = 60000.0; //!< 对手开火距离（米）
   double      mOpponentFireInterval = 5.0;     //!< 对手连发间隔（秒）
   std::string mOpponentMode         = "";      //!< 对手行为档位："" 仅按距离发射，"l1" 追踪迎头 + 发射，"l2" 增加规避
   double      mOpponentEvadeRange   = 15000.0; //!< L2 规避触发半径（米）
   std::string mOpponentEvadeStyle   = "notch";  //!< L2 规避样式：notch（垂直导弹方位）/ drag（背向）
   int         mMaxInFlight          = 2;         //!< 受控方允许的最大在飞弹数（课程可覆盖）
   double      mFireMaxRange         = 60000.0;   //!< 蓝方发射掩码最大射程（米，spec v4）
   double      mFireMaxOffBoresight  = 60.0 * cDEG; //!< 蓝方发射掩码最大离轴角（弧度，spec v4）
   double      mWeaponPressureRange  = 8000.0;    //!< 我方导弹有效压迫触发半径（米，spec v4）
};

//! 观测/动作维度（与 protocol/obs_action_spec.json 对齐）
const int cOBS_DIM  = 36;
const int cMASK_DIM = 15;

//! 观测归一化常量（设计文档 §4.4）
const double cBATTLEFIELD_HALF_M = 75000.0;
const double cALT_MAX_M          = 14000.0;
const double cSPEED_MAX_MPS      = 420.0;
const double cTRACK_RANGE_MAX_M  = 150000.0;
const double cDELTA_ALT_MAX_M    = 10000.0;
const double cCLOSURE_MAX_MPS    = 600.0;
const double cTRACK_AGE_MAX_S    = 10.0;
const double cEARTH_RADIUS_M     = 6378137.0;
const double cBOUNDARY_SAFETY_M  = 30000.0; //!< 按 WSF_AIR_MOVER 每秒离散重下发的闭环结果校准
const double cTRACK_FRESH_MAX_S  = 2.0;     //!< 新鲜航迹判定上限（秒）：超时禁止关雷达且禁止盲射

double Clamp(double aValue, double aMin, double aMax)
{
   return (aValue < aMin) ? aMin : ((aValue > aMax) ? aMax : aValue);
}
double WrapPi(double aAngle)
{
   const double cPI = 3.14159265358979323846;
   while (aAngle > cPI) { aAngle -= 2.0 * cPI; }
   while (aAngle < -cPI) { aAngle += 2.0 * cPI; }
   return aAngle;
}

//! 主航迹列表还会包含导弹等平台；控制与观测必须显式选择配置的目标平台。
template<typename TrackListType>
WsfLocalTrack* FindTrackByTarget(TrackListType& aTrackList, const std::string& aTargetName)
{
   for (unsigned int i = 0; i < aTrackList.GetTrackCount(); ++i)
   {
      WsfLocalTrack* trackPtr = aTrackList.GetTrackEntry(i);
      if ((trackPtr != nullptr) && (aTargetName == trackPtr->GetTargetName().GetString()))
      {
         return trackPtr;
      }
   }
   return nullptr;
}

//! 把一个 one-hot 分支解码为分支内索引；非法编码返回 -1。
int DecodeOneHotBranch(const std::vector<int>& aAction, int aBegin, int aEnd)
{
   int selected = -1;
   for (int i = aBegin; i < aEnd; ++i)
   {
      if ((aAction[i] != 0) && (aAction[i] != 1))
      {
         return -1;
      }
      if (aAction[i] == 1)
      {
         if (selected >= 0)
         {
            return -1;
         }
         selected = i - aBegin;
      }
   }
   return selected;
}

//! 把 WCS 向量（速度等）旋转到本地 ENU（东, 北, 天）
void WcsVectorToEnu(double aLatRad, double aLonRad, const double aWcs[3], double aEnu[3])
{
   const double sinLat = std::sin(aLatRad);
   const double cosLat = std::cos(aLatRad);
   const double sinLon = std::sin(aLonRad);
   const double cosLon = std::cos(aLonRad);
   const double x      = aWcs[0];
   const double y      = aWcs[1];
   const double z      = aWcs[2];

   aEnu[0] = (-sinLon * x) + (cosLon * y);
   aEnu[1] = (-sinLat * cosLon * x) - (sinLat * sinLon * y) + (cosLat * z);
   aEnu[2] = (cosLat * cosLon * x) + (cosLat * sinLon * y) + (sinLat * z);
}

double EnvDouble(const char* aName, double aDefault)
{
   const char* valuePtr = std::getenv(aName);
   return (valuePtr != nullptr) ? std::atof(valuePtr) : aDefault;
}

int EnvInt(const char* aName, int aDefault)
{
   const char* valuePtr = std::getenv(aName);
   return (valuePtr != nullptr) ? std::atoi(valuePtr) : aDefault;
}

bool EnvBool(const char* aName, bool aDefault)
{
   const char* valuePtr = std::getenv(aName);
   if (valuePtr == nullptr)
   {
      return aDefault;
   }
   return (std::atoi(valuePtr) != 0);
}

// ****************************************************************************
//! 周期步进事件：每个 Δt 触发一次，等价于 M1 的 RlStepEvent 骨架。
// ****************************************************************************
class SimulationExtension;

class RlStepEvent : public WsfEvent
{
public:
   RlStepEvent(double aSimTime, SimulationExtension& aExtension)
      : WsfEvent(aSimTime)
      , mExtension(aExtension)
   {
   }

   EventDisposition Execute() override;

private:
   SimulationExtension& mExtension;
};

// ****************************************************************************
//! 仿真扩展：负责挂载周期事件、采集状态、下发控制指令。
// ****************************************************************************
class SimulationExtension : public WsfSimulationExtension
{
public:
   explicit SimulationExtension(const InputData& aData)
      : mData(aData)
   {
   }

   static SimulationExtension& Get(const WsfSimulation& aSimulation)
   {
      return static_cast<SimulationExtension&>(aSimulation.GetExtension(cEXTENSION));
   }

   double GetStepInterval() const { return mData.mStepInterval; }

   void AddedToSimulation() override;
   void Start() override;
   void Complete(double aSimTime) override;

   WsfEvent::EventDisposition OnStep(double aSimTime);

private:
   void WriteTrace(double aSimTime, const std::string& aTag);

   // ---- M1.0 协议侧 ----
   bool ConnectIfNeeded();
   void CloseTransport();
   void BuildObservation(double* aObs);
   void BuildActionMask(int* aMask);

   // ---- M0.6 原子事件（WsfObserver）----
   void OnWeaponFired(double aSimTime, const WsfWeaponEngagement* aEngagementPtr, const WsfTrack* aTrackPtr);
   void OnWeaponTerminated(double aSimTime, const WsfWeaponEngagement* aEngagementPtr);
   void OnPlatformBroken(double aSimTime, WsfPlatform* aPlatformPtr);
   void OnCrashedIntoGround(double aSimTime, WsfPlatform* aPlatformPtr);
   void SetTerminalEvent(double aSimTime, const char* aType, const std::string& aDetail, const char* aReason);
   void RecordEvent(double aSimTime, const char* aType, const std::string& aDetail);
   bool ApplyAction(const std::vector<int>& aAction);
   bool ExchangeObsAction(double aSimTime, bool aDone, const char* aDoneReason, bool& aTerminate);

   InputData     mData;
   int           mStepIndex = 0;
   std::ofstream mTrace;
   bool          mTraceOpened = false;

   std::unique_ptr<rl::ITransport> mTransport;
   bool                            mProtocolActive = false;
   double                          mOriginLat      = 0.0;
   double                          mOriginLon      = 0.0;
   bool                            mOriginSet      = false;
   double                          mInitialAmmo    = 0.0;
   double                          mLastHeading    = 0.0;
   double                          mLastAlt        = 0.0;
   double                          mLastSpeed      = 0.0;
   double                          mOpponentNextFireTime = -1.0;

   // ---- 10 秒航迹记忆（设计文档「主目标航迹选择」）----
   //! 丢锁后 WsfLocalTrack 指针立刻消失；若同时把观测 14–23 清零，策略在规避后
   //! 最需要重捕获的窗口里看不到目标方向。这里保存最后一条有效航迹，
   //! 在 cTRACK_AGE_MAX_S 内按匀速外推，供观测与奖励使用。
   bool   mTrackMemoryValid  = false; //!< 是否存在可外推的最后位置
   double mTrackMemorySeenTime = 0.0; //!< 最后一次在航迹列表里看到该目标的仿真时刻
   double mTrackMemoryDataTime = 0.0; //!< 该航迹数据的最后更新时间（可能远早于 SeenTime）
   double mTrackMemoryEast   = 0.0;   //!< 相对 mOrigin 的 ENU 东向位置（m）
   double mTrackMemoryNorth  = 0.0;   //!< 相对 mOrigin 的 ENU 北向位置（m）
   double mTrackMemoryAlt    = 0.0;   //!< 目标高度（m，LLA）
   double mTrackMemoryVelEnu[3] = {0.0, 0.0, 0.0}; //!< 目标 ENU 速度（m/s）
   bool   mTrackMemoryHasVel = false; //!< 速度是否真实可用；缺失时只外推位置
   bool   mMemoryCueActive   = false; //!< 是否已向传感器发出记忆方位 cue（用于真实航迹恢复后撤销）

   // 事件采集（M0 Exit Criteria 2：事件序列可复现）
   std::vector<std::string>                                                                    mPendingEvents;
   std::ofstream                                                                               mEventFile;
   bool                                                                                        mEventFileOpened = false;
   std::unique_ptr<WsfObserver::WeaponFiredCallback::CallbackType>                             mWeaponFiredCb;
   std::unique_ptr<WsfObserver::WeaponTerminatedCallback::CallbackType>                        mWeaponTerminatedCb;
   std::unique_ptr<WsfObserver::PlatformBrokenCallback::CallbackType>                          mPlatformBrokenCb;
   std::unique_ptr<WsfObserver::CrashedIntoGroundCallback::CallbackType>                       mCrashedCb;
   int                                                                                         mLastRadarOn = -1;
   bool                                                                                        mTerminal = false;
   std::string                                                                                 mTerminalReason;
   std::unordered_set<std::string>                                                             mPressuredMissiles;
   int                                                                                         mBoundaryTurnDir = 0; //!< 边界盾锁存方向（-1 左转 / +1 右转 / 0 未锁存）
};

// ----------------------------------------------------------------------------
void SimulationExtension::AddedToSimulation()
{
   WsfSimulation& simulation = GetSimulation();
   std::cout << "[rl_bridge] AddedToSimulation: t=" << simulation.GetSimTime()
             << " s, platforms=" << simulation.GetPlatformCount() << ", dt=" << mData.mStepInterval
             << " s, controlled='" << mData.mPlatform << "'\n";

   // 原子事件订阅：发射 / 平台销毁（击毁后删除）
   // 注意：UtCallbackListN::Connect 返回的句柄由调用方持有，必须保存，否则回调会被析构。
   mWeaponFiredCb = WsfObserver::WeaponFired(&simulation)
                       .Connect([this](double aSimTime, const WsfWeaponEngagement* aEngagementPtr,
                                       const WsfTrack* aTrackPtr)
                                { OnWeaponFired(aSimTime, aEngagementPtr, aTrackPtr); });
   mWeaponTerminatedCb = WsfObserver::WeaponTerminated(&simulation)
                            .Connect([this](double aSimTime, const WsfWeaponEngagement* aEngagementPtr)
                                     { OnWeaponTerminated(aSimTime, aEngagementPtr); });
   mPlatformBrokenCb = WsfObserver::PlatformBroken(&simulation)
                          .Connect([this](double aSimTime, WsfPlatform* aPlatformPtr)
                                   { OnPlatformBroken(aSimTime, aPlatformPtr); });
   mCrashedCb = WsfObserver::CrashedIntoGround(&simulation)
                   .Connect([this](double aSimTime, WsfPlatform* aPlatformPtr)
                            { OnCrashedIntoGround(aSimTime, aPlatformPtr); });

   // M0 关键点：在 t=0 立刻挂上第一个周期事件，用于验证 AddedToSimulation() 与 WsfEvent 链路。
   simulation.AddEvent(ut::make_unique<RlStepEvent>(simulation.GetSimTime(), *this));
}

// ----------------------------------------------------------------------------
void SimulationExtension::OnWeaponFired(double                              aSimTime,
                                        const WsfWeaponEngagement*             aEngagementPtr,
                                        const WsfTrack*                        aTrackPtr)
{
   std::string weaponName = (aEngagementPtr != nullptr) ? aEngagementPtr->GetWeaponPlatformName().GetString() : "?";
   std::string targetName = (aTrackPtr != nullptr) ? aTrackPtr->GetTargetName().GetString() : "?";
   RecordEvent(aSimTime, "FIRE", weaponName + "->" + targetName);
}

// ----------------------------------------------------------------------------
void SimulationExtension::OnWeaponTerminated(double aSimTime, const WsfWeaponEngagement* aEngagementPtr)
{
   if (aEngagementPtr == nullptr)
   {
      RecordEvent(aSimTime, "WEAPON_MISSED", "?");
      return;
   }

   const std::string weaponName = aEngagementPtr->GetWeaponPlatformName().GetString();
   const std::string targetName = aEngagementPtr->GetIntendedTargetName().GetString();
   const auto        result     = aEngagementPtr->GetTargetResult();
   const std::string detail     = weaponName + "->" + targetName;
   if ((result == WsfWeaponEffects::cDAMAGED) || (result == WsfWeaponEffects::cKILLED))
   {
      RecordEvent(aSimTime, "WEAPON_HIT", detail);
   }
   else
   {
      RecordEvent(aSimTime, "WEAPON_MISSED", detail);
   }
}

// ----------------------------------------------------------------------------
void SimulationExtension::OnPlatformBroken(double aSimTime, WsfPlatform* aPlatformPtr)
{
   if (aPlatformPtr == nullptr)
   {
      return;
   }
   if (!GetSimulation().IsActive())
   {
      return;
   }
   const std::string name = aPlatformPtr->GetName();
   if (name == mData.mPlatform)
   {
      SetTerminalEvent(aSimTime, "OWN_KILLED", name, "own_killed");
   }
   else if (name == mData.mTarget)
   {
      SetTerminalEvent(aSimTime, "ENEMY_KILLED", name, "enemy_killed");
   }
}

// ----------------------------------------------------------------------------
void SimulationExtension::OnCrashedIntoGround(double aSimTime, WsfPlatform* aPlatformPtr)
{
   if ((aPlatformPtr != nullptr) && (aPlatformPtr->GetName() == mData.mPlatform))
   {
      SetTerminalEvent(aSimTime, "CRASHED", aPlatformPtr->GetName(), "crashed");
   }
}

// ----------------------------------------------------------------------------
void SimulationExtension::SetTerminalEvent(double             aSimTime,
                                           const char*        aType,
                                           const std::string& aDetail,
                                           const char*        aReason)
{
   if (mTerminal)
   {
      return;
   }
   mTerminal       = true;
   mTerminalReason = aReason;
   RecordEvent(aSimTime, aType, aDetail);
}

// ----------------------------------------------------------------------------
void SimulationExtension::RecordEvent(double aSimTime, const char* aType, const std::string& aDetail)
{
   char text[256];
   std::snprintf(text, sizeof(text), "%.3f|%s|%s", aSimTime, aType, aDetail.c_str());

   mPendingEvents.push_back(text);

   if (!mEventFileOpened)
   {
      mEventFileOpened = true;
      const char* eventPathPtr = std::getenv("WSF_RL_EVENTS");
      if (eventPathPtr != nullptr)
      {
         mEventFile.open(eventPathPtr, std::ios::out | std::ios::trunc);
      }
   }
   if (mEventFile.is_open())
   {
      mEventFile << text << '\n';
   }

   std::cout << "[rl_bridge] event " << text << '\n';
}

// ----------------------------------------------------------------------------
void SimulationExtension::Start()
{
   std::cout << "[rl_bridge] Start: t=" << GetSimulation().GetSimTime() << " s\n";
   if (mData.mPort > 0)
   {
      mProtocolActive = ConnectIfNeeded();
      if (!mProtocolActive)
      {
         std::cout << "[rl_bridge] protocol mode requested but connect failed, terminating simulation\n";
         GetSimulation().RequestTermination();
      }
   }
}

// ----------------------------------------------------------------------------
bool SimulationExtension::ConnectIfNeeded()
{
   std::string error;
   mTransport = ut::make_unique<rl::TcpClientTransport>();
   if (!mTransport->Connect(mData.mHost, mData.mPort, error))
   {
      std::cout << "[rl_bridge] ERROR: " << error << '\n';
      return false;
   }
   std::cout << "[rl_bridge] connected to " << mData.mHost << ':' << mData.mPort << '\n';

   // HELLO → 等 HELLO_ACK
   rl::JsonWriter hello;
   hello.BeginObject();
   hello.Field("type", "HELLO");
   hello.Field("protocol_version", 1);
   hello.Field("spec_version", 4);
   hello.Field("afsim_version", "2.9.0");
   hello.Field("step_interval", mData.mStepInterval, 3);
   hello.Field("controlled_platform", mData.mPlatform.c_str());
   hello.Field("target_platform", mData.mTarget.c_str());
   hello.Key("obs_dim");
   hello.Int(cOBS_DIM);
   hello.Key("action_dim");
   hello.Int(cMASK_DIM);
   hello.EndObject();

   std::string frame;
   if (!mTransport->SendFrame(hello.Str(), error) || !mTransport->RecvFrame(frame, error))
   {
      std::cout << "[rl_bridge] ERROR: handshake failed: " << error << '\n';
      CloseTransport();
      return false;
   }

   rl::ActCommand ack;
   rl::ParseAct(frame, ack);
   const std::string ackRaw = rl::FindRawValue(frame, "type");
   if (ackRaw.find("HELLO_ACK") == std::string::npos)
   {
      std::cout << "[rl_bridge] ERROR: unexpected handshake response: " << frame << '\n';
      CloseTransport();
      return false;
   }
   std::cout << "[rl_bridge] handshake done\n";
   return true;
}

// ----------------------------------------------------------------------------
void SimulationExtension::CloseTransport()
{
   if (mTransport)
   {
      mTransport->Close();
      mTransport.reset();
   }
   mProtocolActive = false;
}

// ----------------------------------------------------------------------------
void SimulationExtension::Complete(double aSimTime)
{
   std::cout << "[rl_bridge] Complete: t=" << aSimTime << " s, executed " << mStepIndex << " step(s)\n";
   if (mTrace.is_open())
   {
      mTrace.flush();
   }
   if (mEventFile.is_open())
   {
      mEventFile.flush();
      mEventFile.close();
   }
   std::cout << "[rl_bridge] captured events=" << mPendingEvents.size() << " (pending, not yet reported)\n";
   CloseTransport();
}

// ----------------------------------------------------------------------------
void SimulationExtension::WriteTrace(double aSimTime, const std::string& aTag)
{
   if (!mTraceOpened)
   {
      mTraceOpened = true;
      const char* tracePathPtr = std::getenv("WSF_RL_TRACE");
      if (tracePathPtr != nullptr)
      {
         mTrace.open(tracePathPtr, std::ios::out | std::ios::trunc);
         if (mTrace.is_open())
         {
            mTrace << "step,sim_time_s,lat_deg,lon_deg,alt_m,heading_deg,speed_mps,tag\n";
         }
      }
   }
   if (!mTrace.is_open())
   {
      return;
   }

   WsfSimulation& simulation = GetSimulation();
   WsfPlatform*   platformPtr = simulation.GetPlatformByName(WsfStringId(mData.mPlatform.c_str()));
   if (platformPtr == nullptr)
   {
      return;
   }

   double lat = 0.0;
   double lon = 0.0;
   double alt = 0.0;
   double headingNED = 0.0; //!< 真航向（0 = 正北，顺时针为正），WCS psi 不能用
   double pitchNED   = 0.0;
   double rollNED    = 0.0;
   platformPtr->GetLocationLLA(lat, lon, alt);
   platformPtr->GetOrientationNED(headingNED, pitchNED, rollNED);

   mTrace << mStepIndex << ',' << std::fixed << std::setprecision(3) << aSimTime << ',' << std::setprecision(8)
          << lat << ',' << lon << ',' << std::setprecision(2) << alt << ',' << std::setprecision(4)
          << (headingNED / cDEG) << ',' << std::setprecision(2) << platformPtr->GetSpeed() << ',' << aTag << '\n';
}

// ----------------------------------------------------------------------------
WsfEvent::EventDisposition SimulationExtension::OnStep(double aSimTime)
{
   WsfSimulation& simulation = GetSimulation();
   ++mStepIndex;

   // 安全终止：低于最低高度或越过以首步为中心的 150 km × 150 km 战场。
   WsfPlatform* controlledPtr = simulation.GetPlatformByName(WsfStringId(mData.mPlatform.c_str()));
   if (!mTerminal && (controlledPtr != nullptr))
   {
      double lat = 0.0;
      double lon = 0.0;
      double alt = 0.0;
      controlledPtr->GetLocationLLA(lat, lon, alt);
      if (alt < 1000.0)
      {
         SetTerminalEvent(aSimTime, "CRASHED", mData.mPlatform, "crashed");
      }
      else if (mOriginSet)
      {
         const double east  = (lon - mOriginLon) * cDEG * cEARTH_RADIUS_M * std::cos(mOriginLat * cDEG);
         const double north = (lat - mOriginLat) * cDEG * cEARTH_RADIUS_M;
         if ((std::fabs(east) > cBATTLEFIELD_HALF_M) || (std::fabs(north) > cBATTLEFIELD_HALF_M))
         {
            SetTerminalEvent(aSimTime, "OUT_OF_BOUNDS", mData.mPlatform, "out_of_bounds");
         }
      }
   }

   // ---- 对手行为档位 L1/L2：有航迹时追踪受控平台；L2 在来袭导弹逼近时改为 Notch/置尾 ----
   if ((mData.mOpponentMode == "l1") || (mData.mOpponentMode == "l2"))
   {
      const std::string behaviorName =
         mData.mOpponentPlatform.empty() ? mData.mTarget : mData.mOpponentPlatform;
      WsfPlatform* behaviorOpponentPtr = simulation.GetPlatformByName(WsfStringId(behaviorName.c_str()));
      WsfPlatform* behaviorTargetPtr   = simulation.GetPlatformByName(WsfStringId(mData.mPlatform.c_str()));
      if ((behaviorOpponentPtr != nullptr) && (behaviorTargetPtr != nullptr) &&
          (behaviorOpponentPtr->GetMasterTrackList().GetTrackCount() > 0))
      {
         WsfMover* behaviorMoverPtr = behaviorOpponentPtr->GetMover();
         if (behaviorMoverPtr != nullptr)
         {
            double oppLat = 0.0;
            double oppLon = 0.0;
            double oppAlt = 0.0;
            double tgtLat = 0.0;
            double tgtLon = 0.0;
            double tgtAlt = 0.0;
            behaviorOpponentPtr->GetLocationLLA(oppLat, oppLon, oppAlt);
            behaviorTargetPtr->GetLocationLLA(tgtLat, tgtLon, tgtAlt);
            const double dEast  = (tgtLon - oppLon) * cDEG * cEARTH_RADIUS_M * std::cos(oppLat * cDEG);
            const double dNorth = (tgtLat - oppLat) * cDEG * cEARTH_RADIUS_M;
            if ((std::fabs(dEast) > 1.0) || (std::fabs(dNorth) > 1.0))
            {
               const double cPI = 3.14159265358979323846;
               double       desiredHeading = std::atan2(dEast, dNorth);
               bool         evading        = false;

               // L2：最近来袭导弹进入规避半径时，改为 Notch（垂直导弹方位）或置尾（背向）
               if (mData.mOpponentMode == "l2")
               {
                  const WsfStringId missileCategory("missile");
                  WsfPlatform*      nearestMissilePtr = nullptr;
                  double            nearestRange      = mData.mOpponentEvadeRange;
                  double            opponentVelWcs[3] = {0.0, 0.0, 0.0};
                  double            opponentVelEnu[3] = {0.0, 0.0, 0.0};
                  behaviorOpponentPtr->GetVelocityWCS(opponentVelWcs);
                  WcsVectorToEnu(oppLat * cDEG, oppLon * cDEG, opponentVelWcs, opponentVelEnu);
                  for (size_t i = 0; i < simulation.GetPlatformCount(); ++i)
                  {
                     WsfPlatform* candidatePtr = simulation.GetPlatformEntry(i);
                     if ((candidatePtr == nullptr) || (candidatePtr == behaviorOpponentPtr) ||
                         (candidatePtr->GetSideId() == behaviorOpponentPtr->GetSideId()) ||
                         (!candidatePtr->IsCategoryMember(missileCategory)))
                     {
                        continue;
                     }
                     double candLat = 0.0;
                     double candLon = 0.0;
                     double candAlt = 0.0;
                     candidatePtr->GetLocationLLA(candLat, candLon, candAlt);
                     const double candEast  = (candLon - oppLon) * cDEG * cEARTH_RADIUS_M * std::cos(oppLat * cDEG);
                     const double candNorth = (candLat - oppLat) * cDEG * cEARTH_RADIUS_M;
                     const double candRange = std::sqrt((candEast * candEast) + (candNorth * candNorth));
                     if ((candRange < 1.0) || (candRange >= nearestRange))
                     {
                        continue;
                     }

                     double candidateVelWcs[3] = {0.0, 0.0, 0.0};
                     double candidateVelEnu[3] = {0.0, 0.0, 0.0};
                     candidatePtr->GetVelocityWCS(candidateVelWcs);
                     WcsVectorToEnu(oppLat * cDEG, oppLon * cDEG, candidateVelWcs, candidateVelEnu);
                     const double closure = -(((candidateVelEnu[0] - opponentVelEnu[0]) * (candEast / candRange)) +
                                              ((candidateVelEnu[1] - opponentVelEnu[1]) * (candNorth / candRange)));
                     if (closure > 0.0)
                     {
                        nearestRange      = candRange;
                        nearestMissilePtr = candidatePtr;
                     }
                  }
                  if (nearestMissilePtr != nullptr)
                  {
                     double missLat = 0.0;
                     double missLon = 0.0;
                     double missAlt = 0.0;
                     nearestMissilePtr->GetLocationLLA(missLat, missLon, missAlt);
                     const double missEast  = (missLon - oppLon) * cDEG * cEARTH_RADIUS_M * std::cos(oppLat * cDEG);
                     const double missNorth = (missLat - oppLat) * cDEG * cEARTH_RADIUS_M;
                     const double bearingToMissile = std::atan2(missEast, missNorth);

                     double currentHeading = 0.0;
                     double currentPitch   = 0.0;
                     double currentRoll    = 0.0;
                     behaviorOpponentPtr->GetOrientationNED(currentHeading, currentPitch, currentRoll);

                     if (mData.mOpponentEvadeStyle == "drag")
                     {
                        desiredHeading = WrapPi(bearingToMissile + cPI);
                     }
                     else
                     {
                        const double leftHeading  = WrapPi(bearingToMissile + (cPI / 2.0));
                        const double rightHeading = WrapPi(bearingToMissile - (cPI / 2.0));
                        const double leftDelta    = std::fabs(WrapPi(leftHeading - currentHeading));
                        const double rightDelta   = std::fabs(WrapPi(rightHeading - currentHeading));
                        desiredHeading            = (leftDelta <= rightDelta) ? leftHeading : rightHeading;
                     }
                     evading = true;
                     if ((mStepIndex % 10) == 0)
                     {
                        std::cout << "[rl_bridge] L2 evade: missile range=" << std::fixed << std::setprecision(0)
                                  << nearestRange << " m, turn to " << std::setprecision(1)
                                  << (desiredHeading / cDEG) << " deg\n";
                     }
                  }
               }

               behaviorMoverPtr->TurnToHeading(aSimTime, desiredHeading, 20.0, WsfPath::cTURN_DIR_SHORTEST);
               if (!evading && ((mStepIndex % 10) == 0))
               {
                  std::cout << "[rl_bridge] " << mData.mOpponentMode << " track: turn to "
                            << (desiredHeading / cDEG) << " deg\n";
               }
            }
         }
      }
   }

   // ---- 对手开火规则：L0 不开火；其余档位有航迹且进入射程时按固定间隔发射 ----
   if ((!mData.mOpponentWeapon.empty()) && (mData.mOpponentMode != "l0"))
   {
      const std::string opponentName =
         mData.mOpponentPlatform.empty() ? mData.mTarget : mData.mOpponentPlatform;
      WsfPlatform* opponentPtr = simulation.GetPlatformByName(WsfStringId(opponentName.c_str()));
      if (opponentPtr != nullptr)
      {
         WsfWeapon* opponentWeaponPtr =
            opponentPtr->GetComponent<WsfWeapon>(WsfStringId(mData.mOpponentWeapon.c_str()));
         if (opponentWeaponPtr != nullptr)
         {
            auto& opponentTracks = opponentPtr->GetMasterTrackList();
            WsfLocalTrack* opponentTrackPtr = FindTrackByTarget(opponentTracks, mData.mPlatform);
            const bool inRange = (opponentTrackPtr != nullptr) && opponentTrackPtr->RangeValid() &&
                                 (opponentTrackPtr->GetRange() <= mData.mOpponentFireRange);
            if (inRange && (aSimTime >= mOpponentNextFireTime))
            {
               const WsfWeapon::FireResult fireResult = opponentWeaponPtr->Fire(
                  aSimTime, WsfWeapon::FireTarget(opponentTrackPtr), WsfWeapon::FireOptions());
               if (fireResult)
               {
                  mOpponentNextFireTime = aSimTime + mData.mOpponentFireInterval;
               }
            }
         }
      }
   }

   // ---- 我方导弹有效压迫检测：单枚导弹首次高速逼近目标至压迫半径内时记录一次 ----
   if (!mTerminal && !mData.mWeaponName.empty() && (mData.mWeaponPressureRange > 0.0))
   {
      WsfPlatform* targetPtr = simulation.GetPlatformByName(WsfStringId(mData.mTarget.c_str()));
      if (targetPtr != nullptr)
      {
         double tgtLat       = 0.0;
         double tgtLon       = 0.0;
         double tgtAlt       = 0.0;
         double tgtVelWcs[3] = {0.0, 0.0, 0.0};
         double tgtVelEnu[3] = {0.0, 0.0, 0.0};
         targetPtr->GetLocationLLA(tgtLat, tgtLon, tgtAlt);
         targetPtr->GetVelocityWCS(tgtVelWcs);
         WcsVectorToEnu(tgtLat * cDEG, tgtLon * cDEG, tgtVelWcs, tgtVelEnu);

         const std::string weaponPrefix = mData.mPlatform + "_" + mData.mWeaponName + "_";
         for (size_t i = 0; i < simulation.GetPlatformCount(); ++i)
         {
            WsfPlatform* candPtr = simulation.GetPlatformEntry(i);
            if ((candPtr == nullptr) || (candPtr == targetPtr))
            {
               continue;
            }
            const std::string candName = candPtr->GetName();
            if ((candName.compare(0, weaponPrefix.size(), weaponPrefix) != 0) ||
                (mPressuredMissiles.count(candName) > 0))
            {
               continue;
            }
            double candLat       = 0.0;
            double candLon       = 0.0;
            double candAlt       = 0.0;
            double candVelWcs[3] = {0.0, 0.0, 0.0};
            double candVelEnu[3] = {0.0, 0.0, 0.0};
            candPtr->GetLocationLLA(candLat, candLon, candAlt);
            candPtr->GetVelocityWCS(candVelWcs);
            WcsVectorToEnu(tgtLat * cDEG, tgtLon * cDEG, candVelWcs, candVelEnu);

            const double dEast  = (candLon - tgtLon) * cDEG * cEARTH_RADIUS_M * std::cos(tgtLat * cDEG);
            const double dNorth = (candLat - tgtLat) * cDEG * cEARTH_RADIUS_M;
            const double dAlt   = candAlt - tgtAlt;
            const double dist   = std::sqrt((dEast * dEast) + (dNorth * dNorth) + (dAlt * dAlt));
            if ((dist > 1.0) && (dist <= mData.mWeaponPressureRange))
            {
               const double closure =
                  -((((candVelEnu[0] - tgtVelEnu[0]) * dEast) + ((candVelEnu[1] - tgtVelEnu[1]) * dNorth) +
                     ((candVelEnu[2] - tgtVelEnu[2]) * dAlt)) /
                    dist);
               if (closure > 0.0)
               {
                  mPressuredMissiles.insert(candName);
                  RecordEvent(aSimTime, "WEAPON_PRESSURE", candName + "->" + mData.mTarget);
               }
            }
         }
      }
   }

   // ---- M1.0 控制通道：每步 OBS → 等待 ACT → 应用动作 ----
   if (mProtocolActive)
   {
      const bool maxStepsReached = (mData.mMaxSteps > 0) && (mStepIndex >= mData.mMaxSteps);
      const bool done            = mTerminal || maxStepsReached;
      const char* doneReason     = mTerminal ? mTerminalReason.c_str() : "max_steps";
      bool       terminate = false;
      if (!ExchangeObsAction(aSimTime, done, doneReason, terminate))
      {
         std::cout << "[rl_bridge] link failure, terminating simulation\n";
         simulation.RequestTermination();
         return WsfEvent::cDELETE;
      }
      if (terminate || done)
      {
         simulation.RequestTermination();
         return WsfEvent::cDELETE;
      }
      WriteTrace(aSimTime, "step");
      return WsfEvent::cRESCHEDULE;
   }

   WsfPlatform* platformPtr = simulation.GetPlatformByName(WsfStringId(mData.mPlatform.c_str()));
   WsfPlatform* targetPtr   = simulation.GetPlatformByName(WsfStringId(mData.mTarget.c_str()));

   WriteTrace(aSimTime, "sample");

   if (platformPtr == nullptr)
   {
      std::cout << "[rl_bridge] step=" << mStepIndex << " t=" << aSimTime << " ERROR: platform '"
                << mData.mPlatform << "' not found\n";
   }
   else
   {
      double lat = 0.0;
      double lon = 0.0;
      double alt = 0.0;
      double headingNED = 0.0;
      double pitchNED   = 0.0;
      double rollNED    = 0.0;
      double locationWCS[3] = {0.0, 0.0, 0.0};
      platformPtr->GetLocationLLA(lat, lon, alt);
      platformPtr->GetOrientationNED(headingNED, pitchNED, rollNED);
      platformPtr->GetLocationWCS(locationWCS);

      std::cout << "[rl_bridge] step=" << mStepIndex << " t=" << std::fixed << std::setprecision(1) << aSimTime
                << " s lat=" << std::setprecision(6) << lat << " lon=" << lon << " alt=" << std::setprecision(1)
                << alt << " m hdg=" << std::setprecision(2) << (headingNED / cDEG) << " deg spd=" << std::setprecision(1)
                << platformPtr->GetSpeed() << " m/s";

      if (targetPtr != nullptr)
      {
         double targetWCS[3] = {0.0, 0.0, 0.0};
         targetPtr->GetLocationWCS(targetWCS);
         const double dx = targetWCS[0] - locationWCS[0];
         const double dy = targetWCS[1] - locationWCS[1];
         const double dz = targetWCS[2] - locationWCS[2];
         const double range = std::sqrt((dx * dx) + (dy * dy) + (dz * dz));
         std::cout << " rng_to_target=" << std::setprecision(0) << range << " m";
      }
      std::cout << '\n';

      // ---- 控制指令演示（M0 验收：转向 / 变速 / 变高必须在仿真中产生可观测效果）----
      WsfMover* moverPtr = platformPtr->GetMover();
      if (moverPtr != nullptr)
      {
         if (mStepIndex == 2)
         {
            const bool ok = moverPtr->GoToSpeed(aSimTime, 250.0, 10.0, true);
            std::cout << "[rl_bridge]   cmd GoToSpeed(250 m/s) -> " << (ok ? "accepted" : "rejected") << '\n';
            WriteTrace(aSimTime, "cmd_speed");
         }
         else if (mStepIndex == 6)
         {
            const bool ok = moverPtr->TurnToHeading(aSimTime, 90.0 * cDEG, 20.0, WsfPath::cTURN_DIR_SHORTEST);
            std::cout << "[rl_bridge]   cmd TurnToHeading(90 deg) -> " << (ok ? "accepted" : "rejected") << '\n';
            WriteTrace(aSimTime, "cmd_heading");
         }
         else if (mStepIndex == 10)
         {
            const bool ok = moverPtr->GoToAltitude(aSimTime, alt - 1000.0, 30.0, true);
            std::cout << "[rl_bridge]   cmd GoToAltitude(" << (alt - 1000.0) << " m) -> "
                      << (ok ? "accepted" : "rejected") << '\n';
            WriteTrace(aSimTime, "cmd_altitude");
         }
      }
      else
      {
         std::cout << "[rl_bridge]   WARNING: platform has no mover\n";
      }

      // ---- M0.5：传感器开关 / 航迹查询 / 武器发射 ----
      if (!mData.mSensorName.empty())
      {
         WsfSensor* sensorPtr = platformPtr->GetComponent<WsfSensor>(WsfStringId(mData.mSensorName.c_str()));
         if (sensorPtr == nullptr)
         {
            std::cout << "[rl_bridge]   sensor '" << mData.mSensorName << "' NOT FOUND\n";
         }
         else
         {
            WsfTrackList sensorTracks;
            sensorPtr->GetActiveTrackList(sensorTracks);
            std::cout << "[rl_bridge]   sensor " << mData.mSensorName
                      << " turned_on=" << (sensorPtr->IsTurnedOn() ? 1 : 0)
                      << " sensor_tracks=" << sensorTracks.GetTrackCount();
            if (mStepIndex == 1)
            {
               sensorPtr->TurnOn(aSimTime);
               std::cout << " -> TurnOn";
            }
            else if (mStepIndex == mData.mSensorOffStep)
            {
               sensorPtr->TurnOff(aSimTime);
               std::cout << " -> TurnOff";
            }
            std::cout << '\n';
         }
      }

      // 主航迹列表：RL 观测的航迹来源
      auto& trackList = platformPtr->GetMasterTrackList();
      std::cout << "[rl_bridge]   tracks=" << trackList.GetTrackCount();
      WsfLocalTrack* trackPtr = FindTrackByTarget(trackList, mData.mTarget);
      if (trackPtr != nullptr)
      {
         std::cout << " target='" << trackPtr->GetTargetName() << "'";
         if (trackPtr->RangeValid())
         {
            std::cout << " range=" << std::fixed << std::setprecision(0) << trackPtr->GetRange() << " m"
                      << " bearing=" << std::setprecision(2) << (trackPtr->GetBearing() / cDEG) << " deg";
         }
      }
      std::cout << '\n';

      if (!mData.mWeaponName.empty())
      {
         WsfWeapon* weaponPtr = platformPtr->GetComponent<WsfWeapon>(WsfStringId(mData.mWeaponName.c_str()));
         if (weaponPtr == nullptr)
         {
            std::cout << "[rl_bridge]   weapon '" << mData.mWeaponName << "' NOT FOUND\n";
         }
         else
         {
            std::cout << "[rl_bridge]   weapon " << mData.mWeaponName
                      << " qty=" << weaponPtr->GetQuantityRemaining();
            if ((mData.mFireStep > 0) && (mStepIndex == mData.mFireStep))
            {
               const WsfWeapon::FireResult fireResult =
                  weaponPtr->Fire(aSimTime, WsfWeapon::FireTarget(trackPtr), WsfWeapon::FireOptions());
               std::cout << " Fire -> " << (fireResult ? "success" : "failed");
               WriteTrace(aSimTime, fireResult ? "fire_ok" : "fire_fail");
            }
            std::cout << '\n';
         }
      }
   }

   // ---- 结束条件 ----
   if ((mData.mMaxSteps > 0) && (mStepIndex >= mData.mMaxSteps))
   {
      std::cout << "[rl_bridge] reached max_steps=" << mData.mMaxSteps << ", terminating simulation\n";
      if (mData.mTerminate)
      {
         simulation.RequestTermination();
      }
      return WsfEvent::cDELETE;
   }

   return WsfEvent::cRESCHEDULE;
}

// ----------------------------------------------------------------------------
WsfEvent::EventDisposition RlStepEvent::Execute()
{
   const WsfEvent::EventDisposition disposition = mExtension.OnStep(GetTime());
   if (disposition == WsfEvent::cRESCHEDULE)
   {
      SetTime(GetTime() + mExtension.GetStepInterval());
   }
   return disposition;
}

// ----------------------------------------------------------------------------
//! 36 维观测（字段顺序严格对应 protocol/obs_action_spec.json）
//!
//! 说明：M1.0 用"首步位置为原点"的小范围 ENU 近似；目标进入角(AA)、高度差、
//!       目标速度、燃油、告警等字段暂置 0/1 并在 spec 中标 source=approximated。
void SimulationExtension::BuildObservation(double* aObs)
{
   for (int i = 0; i < cOBS_DIM; ++i)
   {
      aObs[i] = 0.0;
   }

   WsfSimulation& simulation = GetSimulation();
   WsfPlatform*   platformPtr = simulation.GetPlatformByName(WsfStringId(mData.mPlatform.c_str()));
   if (platformPtr == nullptr)
   {
      return;
   }

   double lat = 0.0;
   double lon = 0.0;
   double alt = 0.0;
   double headingNED = 0.0;
   double pitchNED   = 0.0;
   double rollNED    = 0.0;
   platformPtr->GetLocationLLA(lat, lon, alt);
   platformPtr->GetOrientationNED(headingNED, pitchNED, rollNED);

   if (!mOriginSet)
   {
      mOriginLat = lat;
      mOriginLon = lon;
      mOriginSet = true;
   }

   const double east  = (lon - mOriginLon) * cDEG * cEARTH_RADIUS_M * std::cos(mOriginLat * cDEG);
   const double north = (lat - mOriginLat) * cDEG * cEARTH_RADIUS_M;
   const double speed = platformPtr->GetSpeed();

   aObs[0]  = Clamp(east / cBATTLEFIELD_HALF_M, -1.0, 1.0);
   aObs[1]  = Clamp(north / cBATTLEFIELD_HALF_M, -1.0, 1.0);
   aObs[2]  = Clamp(alt / cALT_MAX_M, 0.0, 1.0);
   aObs[3]  = Clamp(speed / cSPEED_MAX_MPS, 0.0, 1.0);
   aObs[4]  = std::sin(headingNED);
   aObs[5]  = std::cos(headingNED);
   aObs[6]  = Clamp(pitchNED / (90.0 * cDEG), -1.0, 1.0);
   aObs[7]  = Clamp(rollNED / (180.0 * cDEG), -1.0, 1.0);
   // 自机速度（WCS→ENU），供威胁接近率与边界掩码复用
   double ownVelWCS[3] = {0.0, 0.0, 0.0};
   double ownVelEnu[3] = {0.0, 0.0, 0.0};
   platformPtr->GetVelocityWCS(ownVelWCS);
   WcsVectorToEnu(lat * cDEG, lon * cDEG, ownVelWCS, ownVelEnu);

   // own_fuel_ratio：真实燃油余量
   double fuelRatio = 1.0;
   if (WsfFuel* fuelPtr = platformPtr->GetFuel())
   {
      const double maxQuantity = fuelPtr->GetMaximumQuantity();
      if (maxQuantity > 0.0)
      {
         fuelRatio = Clamp(fuelPtr->GetQuantityRemaining() / maxQuantity, 0.0, 1.0);
      }
   }
   aObs[8] = fuelRatio;

   // 弹药 / 雷达
   if (!mData.mWeaponName.empty())
   {
      WsfWeapon* weaponPtr = platformPtr->GetComponent<WsfWeapon>(WsfStringId(mData.mWeaponName.c_str()));
      if (weaponPtr != nullptr)
      {
         const double remaining = weaponPtr->GetQuantityRemaining();
         if (mInitialAmmo <= 0.0 && remaining > 0.0)
         {
            mInitialAmmo = remaining;
         }
         aObs[9]  = (mInitialAmmo > 0.0) ? Clamp(remaining / mInitialAmmo, 0.0, 1.0) : 0.0;
         aObs[11] = weaponPtr->IsReloading() ? 1.0 : 0.0; // 冷却期近似（AFSIM 不直接暴露剩余冷却）

         // 在飞弹数：同侧且名称前缀为 "<被控平台>_<武器>_" 的平台
         const std::string weaponPrefix = mData.mPlatform + "_" + mData.mWeaponName + "_";
         int               inFlight     = 0;
         for (size_t i = 0; i < simulation.GetPlatformCount(); ++i)
         {
            WsfPlatform* otherPtr = simulation.GetPlatformEntry(i);
            if ((otherPtr == nullptr) || (otherPtr->GetSideId() != platformPtr->GetSideId()))
            {
               continue;
            }
            const std::string otherName = otherPtr->GetName();
            if (otherName.compare(0, weaponPrefix.size(), weaponPrefix) == 0)
            {
               ++inFlight;
            }
         }
         aObs[12] = Clamp(inFlight / static_cast<double>(std::max(1, mData.mMaxInFlight)), 0.0, 1.0);
      }
   }
   if (!mData.mSensorName.empty())
   {
      WsfSensor* sensorPtr = platformPtr->GetComponent<WsfSensor>(WsfStringId(mData.mSensorName.c_str()));
      aObs[10] = (sensorPtr != nullptr && sensorPtr->IsTurnedOn()) ? 1.0 : 0.0;
   }

   // 主目标航迹
   auto&         trackList = platformPtr->GetMasterTrackList();
   WsfLocalTrack* trackPtr = FindTrackByTarget(trackList, mData.mTarget);
   if (trackPtr != nullptr)
   {
      aObs[14] = 1.0;
      if (trackPtr->RangeValid())
      {
         const double range = trackPtr->GetRange();
         aObs[15] = Clamp(range / cTRACK_RANGE_MAX_M, 0.0, 1.0);
         if (trackPtr->BearingValid())
         {
            const double ata = WrapPi(trackPtr->GetBearing() - headingNED);
            aObs[16] = std::sin(ata); // track_sin_ata
            aObs[17] = std::cos(ata); // track_cos_ata
         }
      }
      // 航迹位置（WCS → LLA → 相对原点的 ENU），供高度差与接近率复用
      double trackEast    = 0.0;
      double trackNorth   = 0.0;
      double trackAlt     = alt; //!< 缺高度时按同高处理，维持既有 delta_alt=0 口径
      bool   haveTrackPos = false;
      if (trackPtr->LocationValid())
      {
         double trackWCS[3] = {0.0, 0.0, 0.0};
         double trackLat    = 0.0;
         double trackLon    = 0.0;
         trackPtr->GetLocationWCS(trackWCS);
         UtEntity::ConvertWCSToLLA(trackWCS, trackLat, trackLon, trackAlt);
         aObs[20]    = Clamp((trackAlt - alt) / cDELTA_ALT_MAX_M, -1.0, 1.0);
         trackEast   = (trackLon - mOriginLon) * cDEG * cEARTH_RADIUS_M * std::cos(mOriginLat * cDEG);
         trackNorth  = (trackLat - mOriginLat) * cDEG * cEARTH_RADIUS_M;
         haveTrackPos = true;
      }
      else if (trackPtr->RangeValid() && trackPtr->BearingValid())
      {
         // 本课程雷达航迹实测只有极坐标（LocationValid() 恒为 false）。若只认 WCS
         // 位置，10 秒记忆永远拿不到位置，丢锁后仍会全零，修复等于没做。
         // 这里用斜距+视线方位重建 ENU；斜距含高度差，水平距离略被高估。
         const double range = trackPtr->GetRange();
         trackEast          = east + (std::sin(trackPtr->GetBearing()) * range);
         trackNorth         = north + (std::cos(trackPtr->GetBearing()) * range);
         haveTrackPos       = true;
      }

      if (haveTrackPos)
      {
         // 刷新记忆：丢锁后只能靠这份最后位置与更新时间做外推。
         // 位置无效时不覆盖旧记忆，避免一次坏点把可用于重捕获的航迹抹掉。
         mTrackMemoryEast     = trackEast;
         mTrackMemoryNorth    = trackNorth;
         mTrackMemoryAlt      = trackAlt;
         // 两个时间必须分开：本场景雷达侧向失探后，航迹对象仍被 track_processor
         // 保留到 purge（约 60 秒），DataTime 早已停滞，但 SeenTime 每步都在刷新。
         // 记忆窗口用 SeenTime 判"是否刚丢锁"，外推量用 DataTime 补偿陈旧数据。
         mTrackMemorySeenTime = simulation.GetSimTime();
         mTrackMemoryDataTime = trackPtr->GetUpdateTime();
         mTrackMemoryValid    = true;
      }

      // track_sin_aa / cos_aa：目标进入角 = wrap(目标航向 - 视线方位)
      double trackVelEnu[3] = {0.0, 0.0, 0.0};
      const bool haveTrackVel = trackPtr->VelocityValid();
      if (haveTrackVel)
      {
         double trackVelWCS[3] = {0.0, 0.0, 0.0};
         trackPtr->GetVelocityWCS(trackVelWCS);
         WcsVectorToEnu(lat * cDEG, lon * cDEG, trackVelWCS, trackVelEnu);
         const double targetSpeed = std::sqrt((trackVelEnu[0] * trackVelEnu[0]) +
                                              (trackVelEnu[1] * trackVelEnu[1]) +
                                              (trackVelEnu[2] * trackVelEnu[2]));
         aObs[22] = Clamp(targetSpeed / cSPEED_MAX_MPS, 0.0, 1.0);

         // 保存目标 ENU 速度：丢锁后位置外推、进入角与接近率都要复用它
         mTrackMemoryVelEnu[0] = trackVelEnu[0];
         mTrackMemoryVelEnu[1] = trackVelEnu[1];
         mTrackMemoryVelEnu[2] = trackVelEnu[2];
         mTrackMemoryHasVel    = true;

         if (trackPtr->BearingValid())
         {
            const double targetHeading = std::atan2(trackVelEnu[0], trackVelEnu[1]);
            const double aspectAngle   = WrapPi(targetHeading - trackPtr->GetBearing());
            aObs[18]                   = std::sin(aspectAngle);
            aObs[19]                   = std::cos(aspectAngle);
         }
      }

      // track_closure_norm：优先用航迹自带距离变化率，缺失时用相对速度投影计算
      if (trackPtr->RangeRateValid())
      {
         aObs[21] = Clamp(trackPtr->GetRangeRate() / cCLOSURE_MAX_MPS, -1.0, 1.0);
      }
      else if (haveTrackVel && haveTrackPos)
      {
         const double dx    = trackEast - east;
         const double dy    = trackNorth - north;
         const double range = std::sqrt((dx * dx) + (dy * dy));
         if (range > 1.0)
         {
            const double closure = -(((trackVelEnu[0] - ownVelEnu[0]) * (dx / range)) +
                                     ((trackVelEnu[1] - ownVelEnu[1]) * (dy / range)));
            aObs[21]             = Clamp(closure / cCLOSURE_MAX_MPS, -1.0, 1.0);
         }
      }
      aObs[23] = Clamp((simulation.GetSimTime() - trackPtr->GetUpdateTime()) / cTRACK_AGE_MAX_S, 0.0, 1.0);

      // 真实航迹已恢复：撤销记忆 cue，避免假航迹长期占用传感器请求列表。
      if (mMemoryCueActive && !mData.mSensorName.empty())
      {
         WsfSensor* sensorPtr = platformPtr->GetComponent<WsfSensor>(WsfStringId(mData.mSensorName.c_str()));
         if (sensorPtr != nullptr)
         {
            sensorPtr->StopTracking(simulation.GetSimTime(),
                                    WsfTrackId(WsfStringId(mData.mPlatform.c_str()), 9001));
         }
         mMemoryCueActive = false;
      }
   }
   else if (mTrackMemoryValid)
   {
      // 丢锁外推：track_has 保持 0 —— 这不是真实航迹，不能解锁发射；
      // 但 15–23 给出按龄期衰减的外推值，让策略在规避后仍有重捕获方向。
      // 超过 cTRACK_AGE_MAX_S 后清除记忆，避免陈旧信息长期滞留。
      const double simTime = simulation.GetSimTime();
      const double seenAge = simTime - mTrackMemorySeenTime; //!< 距最后看到航迹对象的时长
      if ((seenAge >= 0.0) && (seenAge <= cTRACK_AGE_MAX_S))
      {
         // 外推总时长按"数据停更"计，而不是丢锁时长：本场景航迹被保留 60 秒，
         // 若只从丢锁时刻外推，位置会停在几十秒前，方向再准也没用。
         const double extrapAge = std::max(0.0, simTime - mTrackMemoryDataTime);
         const double trackEast  = mTrackMemoryEast + (mTrackMemoryHasVel ? (mTrackMemoryVelEnu[0] * extrapAge) : 0.0);
         const double trackNorth = mTrackMemoryNorth + (mTrackMemoryHasVel ? (mTrackMemoryVelEnu[1] * extrapAge) : 0.0);
         const double trackAlt   = mTrackMemoryAlt + (mTrackMemoryHasVel ? (mTrackMemoryVelEnu[2] * extrapAge) : 0.0);
         const double dEast      = trackEast - east;
         const double dNorth     = trackNorth - north;
         const double dAlt       = trackAlt - alt;
         const double horiz      = std::sqrt((dEast * dEast) + (dNorth * dNorth));
         const double range      = std::sqrt((horiz * horiz) + (dAlt * dAlt));

         aObs[15] = Clamp(range / cTRACK_RANGE_MAX_M, 0.0, 1.0);
         aObs[20] = Clamp(dAlt / cDELTA_ALT_MAX_M, -1.0, 1.0);

         // 本机正在规避机动，旧航迹的相对角已失效，必须用外推后的绝对位置
         // 相对当前本机位置与航向重算 ATA / AA / 接近率。
         if (horiz > 1.0)
         {
            const double bearing = std::atan2(dEast, dNorth); // ENU 东/北 → NED 方位
            const double ata     = WrapPi(bearing - headingNED);
            aObs[16]             = std::sin(ata);
            aObs[17]             = std::cos(ata);

            if (mTrackMemoryHasVel)
            {
               const double vEast  = mTrackMemoryVelEnu[0];
               const double vNorth = mTrackMemoryVelEnu[1];
               const double speed  = std::sqrt((vEast * vEast) + (vNorth * vNorth) +
                                              (mTrackMemoryVelEnu[2] * mTrackMemoryVelEnu[2]));
               aObs[22]            = Clamp(speed / cSPEED_MAX_MPS, 0.0, 1.0);

               const double targetHeading = std::atan2(vEast, vNorth);
               const double aspectAngle   = WrapPi(targetHeading - bearing);
               aObs[18]                   = std::sin(aspectAngle);
               aObs[19]                   = std::cos(aspectAngle);

               const double closure = -(((vEast - ownVelEnu[0]) * (dEast / horiz)) +
                                        ((vNorth - ownVelEnu[1]) * (dNorth / horiz)));
               aObs[21]             = Clamp(closure / cCLOSURE_MAX_MPS, -1.0, 1.0);
            }
         }

         aObs[23] = Clamp(seenAge / cTRACK_AGE_MAX_S, 0.0, 1.0);

         // 记忆方位提示（cue）：把天线/波束转回目标可能所在的方位，否则策略在
         // notch 失探后只能盲飞。用固定 track id，同一请求逐帧更新而不累积；
         // 真实航迹恢复时由上面的分支 StopTracking 撤销。发射掩码不受影响。
         if (!mData.mSensorName.empty() && (horiz > 1.0))
         {
            WsfSensor* sensorPtr = platformPtr->GetComponent<WsfSensor>(WsfStringId(mData.mSensorName.c_str()));
            if (sensorPtr != nullptr)
            {
               // 球坐标以传感器（机头）为参考：方位相对航向，俯仰相对水平面。
               const double cueAz = WrapPi(std::atan2(dEast, dNorth) - headingNED);
               const double cueEl = std::atan2(dAlt, horiz);
               // 目标已被甩到正侧方以外（>90°）时，前向雷达的天线+电扫包线覆盖不到，
               // 发 cue 只会占用请求，交给策略转向重新照射更合理。
               if (std::fabs(cueAz) <= (90.0 * cDEG))
               {
                  WsfTrack cueTrack;
                  cueTrack.SetTrackId(WsfTrackId(WsfStringId(mData.mPlatform.c_str()), 9001));
                  cueTrack.SetTargetName(WsfStringId(mData.mTarget.c_str()));
                  // 调度器（WsfDefaultSensorScheduler:469）用航迹的 WCS 位置算 cue 方向，
                  // 只设球坐标会因 LocationValid=false 而无法指向，必须补绝对位置。
                  const double cueLat = mOriginLat + (trackNorth / (cDEG * cEARTH_RADIUS_M));
                  const double cueLon = mOriginLon + (trackEast /
                                                      (cDEG * cEARTH_RADIUS_M * std::cos(mOriginLat * cDEG)));
                  cueTrack.SetLocationLLA(cueLat, cueLon, trackAlt);
                  cueTrack.SetSphericalMeasurement(simTime, cueAz, cueEl, range, 0.0);
                  mMemoryCueActive = sensorPtr->StartTracking(simTime, cueTrack, WsfStringId("TRACK"));
               }
            }
         }
      }
      else
      {
         mTrackMemoryValid  = false;
         mTrackMemoryHasVel = false;
      }
   }

   // 威胁槽位：只统计敌方「导弹」类平台（来袭威胁），按距离升序取前 2 个。
   struct ThreatInfo
   {
      double mRange         = 0.0;
      double mSinRelBearing = 0.0;
      double mCosRelBearing = 0.0;
      double mClosure       = 0.0;
   };
   std::vector<ThreatInfo> threats;
   bool                    warning = false;

   // 告警：只信 RWR/ESM 的被动探测结果（敌方雷达开机并被接收到才置 1）
   if (!mData.mEsmName.empty())
   {
      WsfSensor* esmPtr = platformPtr->GetComponent<WsfSensor>(WsfStringId(mData.mEsmName.c_str()));
      if (esmPtr != nullptr)
      {
         WsfTrackList esmTracks;
         esmPtr->GetActiveTrackList(esmTracks);
         warning = (esmTracks.GetTrackCount() > 0);
      }
   }

   const WsfStringId missileCategory("missile");
   for (size_t i = 0; i < simulation.GetPlatformCount(); ++i)
   {
      WsfPlatform* otherPtr = simulation.GetPlatformEntry(i);
      if ((otherPtr == nullptr) || (otherPtr == platformPtr) ||
          (otherPtr->GetSideId() == platformPtr->GetSideId()) ||
          (!otherPtr->IsCategoryMember(missileCategory)))
      {
         continue;
      }

      double otherLat = 0.0;
      double otherLon = 0.0;
      double otherAlt = 0.0;
      otherPtr->GetLocationLLA(otherLat, otherLon, otherAlt);

      const double otherEast  = (otherLon - mOriginLon) * cDEG * cEARTH_RADIUS_M * std::cos(mOriginLat * cDEG);
      const double otherNorth = (otherLat - mOriginLat) * cDEG * cEARTH_RADIUS_M;
      const double dx         = otherEast - east;
      const double dy         = otherNorth - north;
      const double range      = std::sqrt((dx * dx) + (dy * dy));
      if ((range < 1.0) || (range > 100000.0))
      {
         continue;
      }

      double otherVelWCS[3] = {0.0, 0.0, 0.0};
      double otherVelEnu[3] = {0.0, 0.0, 0.0};
      otherPtr->GetVelocityWCS(otherVelWCS);
      WcsVectorToEnu(lat * cDEG, lon * cDEG, otherVelWCS, otherVelEnu);

      ThreatInfo info;
      info.mRange          = range;
      const double bearing = std::atan2(dx, dy);
      const double relBrg  = WrapPi(bearing - headingNED);
      info.mSinRelBearing  = std::sin(relBrg);
      info.mCosRelBearing  = std::cos(relBrg);
      info.mClosure        = -(((otherVelEnu[0] - ownVelEnu[0]) * (dx / range)) +
                        ((otherVelEnu[1] - ownVelEnu[1]) * (dy / range)));
      threats.push_back(info);
   }

   std::sort(threats.begin(), threats.end(),
             [](const ThreatInfo& aLhs, const ThreatInfo& aRhs) { return aLhs.mRange < aRhs.mRange; });

   for (int slot = 0; slot < 2; ++slot)
   {
      const int base = 24 + (5 * slot);
      if (slot >= static_cast<int>(threats.size()))
      {
         break;
      }
      aObs[base + 0] = 1.0;
      aObs[base + 1] = Clamp(threats[slot].mRange / 100000.0, 0.0, 1.0);
      aObs[base + 2] = threats[slot].mSinRelBearing;
      aObs[base + 3] = threats[slot].mCosRelBearing;
      aObs[base + 4] = Clamp(threats[slot].mClosure / cCLOSURE_MAX_MPS, -1.0, 1.0);
   }
   aObs[13] = warning ? 1.0 : 0.0;

   // 进展与边界
   if (mData.mMaxSteps > 0)
   {
      aObs[34] = Clamp(static_cast<double>(mData.mMaxSteps - mStepIndex) / mData.mMaxSteps, 0.0, 1.0);
   }
   const double boundary = cBATTLEFIELD_HALF_M - std::max(std::fabs(east), std::fabs(north));
   aObs[35] = Clamp(boundary / cBATTLEFIELD_HALF_M, 0.0, 1.0);
}

// ----------------------------------------------------------------------------
//! 15 维动作掩码：航向/高度/速度/雷达恒可用；发射仅在存在主航迹时可用
void SimulationExtension::BuildActionMask(int* aMask)
{
   for (int i = 0; i < cMASK_DIM; ++i)
   {
      aMask[i] = 1;
   }

   WsfSimulation& simulation = GetSimulation();
   WsfPlatform*   platformPtr = simulation.GetPlatformByName(WsfStringId(mData.mPlatform.c_str()));
   if (platformPtr == nullptr)
   {
      return;
   }
   double lat        = 0.0;
   double lon        = 0.0;
   double alt        = 0.0;
   double headingNED = 0.0;
   double pitchNED   = 0.0;
   double rollNED    = 0.0;
   platformPtr->GetLocationLLA(lat, lon, alt);
   platformPtr->GetOrientationNED(headingNED, pitchNED, rollNED);

   auto&          trackList = platformPtr->GetMasterTrackList();
   WsfLocalTrack* trackPtr  = FindTrackByTarget(trackList, mData.mTarget);
   WsfWeapon*     weaponPtr = mData.mWeaponName.empty()
                                ? nullptr
                                : platformPtr->GetComponent<WsfWeapon>(WsfStringId(mData.mWeaponName.c_str()));

   // 当前课程没有雷达暴露代价；没有新鲜目标航迹时关闭雷达只会造成永久失锁。
   // 航迹恢复更新后重新开放雷达开/关选择，为后续加入电磁对抗保留动作语义。
   const bool targetTrackFresh = (trackPtr != nullptr) &&
                                 ((simulation.GetSimTime() - trackPtr->GetUpdateTime()) <= cTRACK_FRESH_MAX_S);
   if (!targetTrackFresh)
   {
      aMask[11] = 0; // radar_off
   }

   // spec v4：禁止对过时航迹、超近距弹包线或大离轴角目标盲射占槽。
   bool fireAllowed = targetTrackFresh && trackPtr->RangeValid() &&
                      (trackPtr->GetRange() <= mData.mFireMaxRange) && trackPtr->BearingValid() &&
                      (std::fabs(WrapPi(trackPtr->GetBearing() - headingNED)) <= mData.mFireMaxOffBoresight) &&
                      (weaponPtr != nullptr) && (weaponPtr->GetQuantityRemaining() > 0.0) && !weaponPtr->IsReloading();
   if (fireAllowed)
   {
      const std::string weaponPrefix = mData.mPlatform + "_" + mData.mWeaponName + "_";
      int               inFlight     = 0;
      for (size_t i = 0; i < simulation.GetPlatformCount(); ++i)
      {
         WsfPlatform* otherPtr = simulation.GetPlatformEntry(i);
         if ((otherPtr == nullptr) || (otherPtr->GetSideId() != platformPtr->GetSideId()))
         {
            continue;
         }
         const std::string otherName = otherPtr->GetName();
         if (otherName.compare(0, weaponPrefix.size(), weaponPrefix) == 0)
         {
            ++inFlight;
         }
      }
      fireAllowed = (inFlight < std::max(1, mData.mMaxInFlight));
   }
   aMask[14] = fireAllowed ? 1 : 0; // fire_1

   // ---- 边界向心投影掩码（设计文档 §5.3.1）----

   if (!mOriginSet)
   {
      mOriginLat = lat;
      mOriginLon = lon;
      mOriginSet = true;
   }

   const double east         = (lon - mOriginLon) * cDEG * cEARTH_RADIUS_M * std::cos(mOriginLat * cDEG);
   const double north        = (lat - mOriginLat) * cDEG * cEARTH_RADIUS_M;
   const double boundaryDist = cBATTLEFIELD_HALF_M - std::max(std::fabs(east), std::fabs(north));

   if (boundaryDist >= cBOUNDARY_SAFETY_M)
   {
      mBoundaryTurnDir = 0;
      return; // 安全带之外：5 个航向档位全部可用
   }

   const double toCenterEast  = -east;
   const double toCenterNorth = -north;
   const double norm          = std::sqrt((toCenterEast * toCenterEast) + (toCenterNorth * toCenterNorth));
   if (norm < 1.0)
   {
      mBoundaryTurnDir = 0;
      return; // 已在战场中心，无需限制
   }
   const double unitEast  = toCenterEast / norm;
   const double unitNorth = toCenterNorth / norm;

   // 向心投影 g(ψ) = sin(ψ)·uE + cos(ψ)·uN
   auto projection = [&](double aHeading) { return (std::sin(aHeading) * unitEast) + (std::cos(aHeading) * unitNorth); };

   const double currentProjection = projection(headingNED);
   if (currentProjection >= 0.0)
   {
      mBoundaryTurnDir = 0;
      return; // 正在朝战场内部飞
   }

   // WSF_AIR_MOVER 转向有 1 步滞后；几乎垂直冲向边界时每步重选可能在 ±45° 之间左右震荡出界。
   // 一旦进入安全带且向外飞，锁存初次选定的极端回转方向，直到航向转回战场内部再解除。
   if (mBoundaryTurnDir == 0)
   {
      const double leftProj  = projection(headingNED - (45.0 * cDEG));
      const double rightProj = projection(headingNED + (45.0 * cDEG));
      mBoundaryTurnDir       = (leftProj >= rightProj) ? -1 : 1;
   }
   const int keepIdx = (mBoundaryTurnDir < 0) ? 0 : 4;
   for (int i = 0; i < 5; ++i)
   {
      aMask[i] = (i == keepIdx) ? 1 : 0;
   }
}

// ----------------------------------------------------------------------------
//! 动作应用顺序固定：机动 → 雷达 → 发射（设计文档 §5.2 说明 5）
bool SimulationExtension::ApplyAction(const std::vector<int>& aAction)
{
   if (aAction.size() != cMASK_DIM)
   {
      std::cout << "[rl_bridge] ERROR: action dim=" << aAction.size() << " != " << cMASK_DIM << '\n';
      return false;
   }

   const int headingIdx = DecodeOneHotBranch(aAction, 0, 5);
   const int altIdx     = DecodeOneHotBranch(aAction, 5, 8);
   const int speedIdx   = DecodeOneHotBranch(aAction, 8, 11);
   const int radarIdx   = DecodeOneHotBranch(aAction, 11, 13);
   const int fireIdx    = DecodeOneHotBranch(aAction, 13, 15);
   if ((headingIdx < 0) || (altIdx < 0) || (speedIdx < 0) || (radarIdx < 0) || (fireIdx < 0))
   {
      std::cout << "[rl_bridge] ERROR: action must contain exactly one selected item per branch\n";
      return false;
   }

   const double   aSimTime = GetSimulation().GetSimTime();
   WsfSimulation& simulation = GetSimulation();
   WsfPlatform*   platformPtr = simulation.GetPlatformByName(WsfStringId(mData.mPlatform.c_str()));
   if (platformPtr == nullptr)
   {
      std::cout << "[rl_bridge] ERROR: controlled platform not found while applying action\n";
      return false;
   }

   double headingNED = 0.0;
   double pitchNED   = 0.0;
   double rollNED    = 0.0;
   double lat = 0.0;
   double lon = 0.0;
   double alt = 0.0;
   platformPtr->GetOrientationNED(headingNED, pitchNED, rollNED);
   platformPtr->GetLocationLLA(lat, lon, alt);
   const double speed = platformPtr->GetSpeed();

   WsfMover* moverPtr = platformPtr->GetMover();
   if (moverPtr != nullptr)
   {
      static const double cHEADING_DELTA_DEG[5] = {-45.0, -15.0, 0.0, 15.0, 45.0};
      static const double cALT_DELTA_M[3]       = {-1000.0, 0.0, 1000.0};
      static const double cRADIAL_ACCEL         = 20.0;
      static const double cCLIMB_RATE           = 30.0;
      static const double cLINEAR_ACCEL         = 10.0;

      const double targetHeading = WrapPi(headingNED + (cHEADING_DELTA_DEG[headingIdx] * cDEG));
      const double targetAlt     = Clamp(alt + cALT_DELTA_M[altIdx], 1000.0, cALT_MAX_M);
      const double targetSpeed   = Clamp(speed + ((speedIdx == 0) ? -40.0 : ((speedIdx == 2) ? 40.0 : 0.0)),
                                         180.0, cSPEED_MAX_MPS);

      moverPtr->TurnToHeading(aSimTime, targetHeading, cRADIAL_ACCEL, WsfPath::cTURN_DIR_SHORTEST);
      moverPtr->GoToAltitude(aSimTime, targetAlt, cCLIMB_RATE, true);
      moverPtr->GoToSpeed(aSimTime, targetSpeed, cLINEAR_ACCEL, true);
   }

   if (!mData.mSensorName.empty())
   {
      WsfSensor* sensorPtr = platformPtr->GetComponent<WsfSensor>(WsfStringId(mData.mSensorName.c_str()));
      if (sensorPtr != nullptr)
      {
         if (radarIdx == 1)
         {
            sensorPtr->TurnOn(aSimTime);
         }
         else
         {
            sensorPtr->TurnOff(aSimTime);
         }

         // 只在状态真正变化时记录事件，避免每步刷屏
         const int radarOn = sensorPtr->IsTurnedOn() ? 1 : 0;
         if (radarOn != mLastRadarOn)
         {
            mLastRadarOn = radarOn;
            RecordEvent(aSimTime, "RADAR", radarOn ? "on" : "off");
         }
      }
   }

   if ((!mData.mWeaponName.empty()) && (fireIdx == 1))
   {
      auto&          trackList = platformPtr->GetMasterTrackList();
      WsfLocalTrack* trackPtr  = FindTrackByTarget(trackList, mData.mTarget);
      WsfWeapon*     weaponPtr = platformPtr->GetComponent<WsfWeapon>(WsfStringId(mData.mWeaponName.c_str()));
      if ((trackPtr != nullptr) && (weaponPtr != nullptr))
      {
         const WsfWeapon::FireResult result =
            weaponPtr->Fire(aSimTime, WsfWeapon::FireTarget(trackPtr), WsfWeapon::FireOptions());
         std::cout << "[rl_bridge]   fire -> " << (result ? "success" : "failed") << '\n';
      }
   }
   return true;
}

// ----------------------------------------------------------------------------
//! 发送 OBS 并等待 ACT；返回 false 表示链路异常，调用方应终止仿真
bool SimulationExtension::ExchangeObsAction(double aSimTime, bool aDone, const char* aDoneReason, bool& aTerminate)
{
   aTerminate = false;
   if ((!mProtocolActive) || (!mTransport))
   {
      return true;
   }

   double obs[cOBS_DIM];
   int    mask[cMASK_DIM];
   BuildObservation(obs);
   BuildActionMask(mask);

   const std::vector<int> maskVec(mask, mask + cMASK_DIM);

   rl::JsonWriter frame;
   frame.BeginObject();
   frame.Field("type", "OBS");
   frame.Field("step_idx", mStepIndex);
   frame.Field("sim_time", aSimTime, 3);
   frame.Field("done", aDone);
   frame.Field("done_reason", aDone ? aDoneReason : "");
   frame.NumberArray("obs", obs, cOBS_DIM, 6);
   frame.IntArray("action_mask", maskVec);
   frame.Key("events");
   frame.BeginArray();
   for (size_t i = 0; i < mPendingEvents.size(); ++i)
   {
      frame.String(mPendingEvents[i]);
   }
   frame.EndArray();
   frame.EndObject();
   mPendingEvents.clear(); // 每步只上报本步新增事件

   std::string error;
   if (!mTransport->SendFrame(frame.Str(), error))
   {
      std::cout << "[rl_bridge] ERROR: send OBS failed: " << error << '\n';
      return false;
   }

   std::string reply;
   if (!mTransport->RecvFrame(reply, error))
   {
      std::cout << "[rl_bridge] ERROR: recv ACT failed: " << error << '\n';
      return false;
   }

   rl::ActCommand act;
   if (!rl::ParseAct(reply, act))
   {
      std::cout << "[rl_bridge] ERROR: malformed ACT frame\n";
      return false;
   }
   if (act.mStepIdx != mStepIndex)
   {
      std::cout << "[rl_bridge] ERROR: ACT step_idx=" << act.mStepIdx << " does not match OBS step_idx="
                << mStepIndex << '\n';
      return false;
   }
   if (act.mCmd == "TERMINATE")
   {
      aTerminate = true;
      std::cout << "[rl_bridge] ACT TERMINATE received\n";
      return true;
   }

   if (act.mCmd != "STEP")
   {
      std::cout << "[rl_bridge] ERROR: unsupported ACT cmd='" << act.mCmd << "'\n";
      return false;
   }
   if (act.mAction.size() == cMASK_DIM)
   {
      for (int i = 0; i < cMASK_DIM; ++i)
      {
         if ((act.mAction[i] == 1) && (mask[i] == 0))
         {
            std::cout << "[rl_bridge] ERROR: action selects masked index " << i << '\n';
            return false;
         }
      }
   }
   return ApplyAction(act.mAction);
}

// ****************************************************************************
//! 场景扩展：读取 rl_bridge 输入块，并在创建仿真时挂载仿真扩展。
// ****************************************************************************
class ScenarioExtension : public WsfScenarioExtension
{
public:
   bool ProcessInput(UtInput& aInput) override;
   void SimulationCreated(WsfSimulation& aSimulation) override;

private:
   InputData mData;
};

// ----------------------------------------------------------------------------
bool ScenarioExtension::ProcessInput(UtInput& aInput)
{
   bool        handled = false;
   std::string command = aInput.GetCommand();

   if (command == "rl_bridge")
   {
      std::string blockCommand;
      while (aInput.ReadCommand(blockCommand) && (blockCommand != "end_rl_bridge"))
      {
         if (blockCommand == "step_interval")
         {
            // cTIME：支持 "1.0 sec" / "500 ms" 等带单位写法
            aInput.ReadValueOfType(mData.mStepInterval, UtInput::cTIME);
         }
         else if (blockCommand == "platform")
         {
            aInput.ReadValue(mData.mPlatform);
         }
         else if (blockCommand == "target")
         {
            aInput.ReadValue(mData.mTarget);
         }
         else if (blockCommand == "max_steps")
         {
            aInput.ReadValue(mData.mMaxSteps);
         }
         else if (blockCommand == "terminate")
         {
            mData.mTerminate = aInput.ReadBool();
         }
         else if (blockCommand == "sensor")
         {
            aInput.ReadValue(mData.mSensorName);
         }
         else if (blockCommand == "esm")
         {
            aInput.ReadValue(mData.mEsmName);
         }
         else if (blockCommand == "opponent_platform")
         {
            aInput.ReadValue(mData.mOpponentPlatform);
         }
         else if (blockCommand == "opponent_weapon")
         {
            aInput.ReadValue(mData.mOpponentWeapon);
         }
         else if (blockCommand == "opponent_fire_range")
         {
            aInput.ReadValueOfType(mData.mOpponentFireRange, UtInput::cLENGTH);
         }
         else if (blockCommand == "opponent_fire_interval")
         {
            aInput.ReadValueOfType(mData.mOpponentFireInterval, UtInput::cTIME);
         }
         else if (blockCommand == "opponent_mode")
         {
            aInput.ReadValue(mData.mOpponentMode);
         }
         else if (blockCommand == "opponent_evade_range")
         {
            aInput.ReadValueOfType(mData.mOpponentEvadeRange, UtInput::cLENGTH);
         }
         else if (blockCommand == "opponent_evade_style")
         {
            aInput.ReadValue(mData.mOpponentEvadeStyle);
         }
         else if (blockCommand == "max_in_flight")
         {
            aInput.ReadValue(mData.mMaxInFlight);
         }
         else if (blockCommand == "fire_max_range")
         {
            aInput.ReadValueOfType(mData.mFireMaxRange, UtInput::cLENGTH);
         }
         else if (blockCommand == "fire_max_off_boresight")
         {
            aInput.ReadValueOfType(mData.mFireMaxOffBoresight, UtInput::cANGLE);
         }
         else if (blockCommand == "weapon_pressure_range")
         {
            aInput.ReadValueOfType(mData.mWeaponPressureRange, UtInput::cLENGTH);
         }
         else if (blockCommand == "weapon")
         {
            aInput.ReadValue(mData.mWeaponName);
         }
         else if (blockCommand == "sensor_off_step")
         {
            aInput.ReadValue(mData.mSensorOffStep);
         }
         else if (blockCommand == "fire_step")
         {
            aInput.ReadValue(mData.mFireStep);
         }
         else if (blockCommand == "port")
         {
            aInput.ReadValue(mData.mPort);
         }
         else if (blockCommand == "host")
         {
            aInput.ReadValue(mData.mHost);
         }
         else
         {
            throw UtInput::UnknownCommand(aInput);
         }
      }

      // 环境变量覆盖（便于脚本化回归，不改场景文件）
      mData.mStepInterval = EnvDouble("WSF_RL_STEP", mData.mStepInterval);
      mData.mMaxSteps     = EnvInt("WSF_RL_MAX_STEPS", mData.mMaxSteps);
      mData.mTerminate    = EnvBool("WSF_RL_TERMINATE", mData.mTerminate);
      mData.mPort         = EnvInt("WSF_RL_PORT", mData.mPort);

      handled = true;
   }

   return handled;
}

// ----------------------------------------------------------------------------
void ScenarioExtension::SimulationCreated(WsfSimulation& aSimulation)
{
   aSimulation.RegisterExtension(GetExtensionName(), ut::make_unique<SimulationExtension>(mData));
}
} // namespace

// ****************************************************************************
// 插件入口（AFSIM 要求导出 WsfPluginVersion 与 WsfPluginSetup）
// ****************************************************************************
extern "C"
{
   UT_PLUGIN_EXPORT void WsfPluginVersion(UtPluginVersion& aVersion)
   {
      aVersion =
         UtPluginVersion(WSF_PLUGIN_API_MAJOR_VERSION, WSF_PLUGIN_API_MINOR_VERSION, WSF_PLUGIN_API_COMPILER_STRING);
   }

   UT_PLUGIN_EXPORT void WsfPluginSetup(WsfApplication& aApplication)
   {
      if (!aApplication.ExtensionIsRegistered(cEXTENSION))
      {
         aApplication.RegisterFeature(cEXTENSION, cEXTENSION);
         aApplication.RegisterExtension(cEXTENSION, ut::make_unique<WsfDefaultApplicationExtension<ScenarioExtension>>());
      }
   }
}
