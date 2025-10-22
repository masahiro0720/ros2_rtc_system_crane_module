// -*- C++ -*-
// <rtc-template block="description">
/*!
 * @file  CraneplusRTC.cpp
 * @brief CraneplusRTC
 *
 */
// </rtc-template>

#include "CraneplusRTC.h"
#include "Craneplus.h"
#include <iostream> // std::cout のために残す
#include <limits>   // 以前の onExecute の残骸を削除

// Module specification
// <rtc-template block="module_spec">
#if RTM_MAJOR_VERSION >= 2
static const char* const craneplusrtc_spec[] =
#else
static const char* craneplusrtc_spec[] =
#endif
  {
    "implementation_id", "CraneplusRTC",
    "type_name",         "CraneplusRTC",
    "description",       "CraneplusRTC",
    "version",           "1.0.0",
    "vendor",            "rsdlab",
    "category",          "Category",
    "activity_type",     "PERIODIC",
    "kind",              "DataFlowComponent",
    "max_instance",      "1",
    "language",          "C++",
    "lang_type",         "compile",
    // Configuration variables
    "conf.default.port_name", "/dev/ttyUSB0",
    "conf.default.baudrate", "115200",

    // Widget
    "conf.__widget__.port_name", "text",
    "conf.__widget__.baudrate", "text",
    // Constraints

    "conf.__type__.port_name", "string",
    "conf.__type__.baudrate", "long",

    ""
  };
// </rtc-template>

/*!
 * @brief constructor
 * @param manager Maneger Object
 */
CraneplusRTC::CraneplusRTC(RTC::Manager* manager)
    // <rtc-template block="initializer">
  : RTC::DataFlowComponentBase(manager),
    m_ManipulatorCommonInterface_CommonPort("ManipulatorCommonInterface_Common"),
    m_ManipulatorCommonInterface_MiddlePort("ManipulatorCommonInterface_Middle"),
    // 【修正1】InPort を初期化子リストに追加
    m_markerIdIn("marker_id_in", m_markerId) 
    // </rtc-template>
{
}

/*!
 * @brief destructor
 */
CraneplusRTC::~CraneplusRTC()
{
}



RTC::ReturnCode_t CraneplusRTC::onInitialize()
{
  // Registration: InPort/OutPort/Service
  // <rtc-template block="registration">
  // Set InPort buffers
  // 【修正2】InPort を RTC に登録
  addInPort("marker_id_in", m_markerIdIn);
  
  // Set OutPort buffer

  
  // Set service provider to Ports
  m_ManipulatorCommonInterface_CommonPort.registerProvider("ManipulatorCommonInterface_Common", "JARA_ARM::ManipulatorCommonInterface_Common", m_ManipulatorCommonInterface_Common);
  m_ManipulatorCommonInterface_MiddlePort.registerProvider("ManipulatorCommonInterface_Middle", "JARA_ARM::ManipulatorCommonInterface_Middle", m_ManipulatorCommonInterface_Middle);
  
  // Set service consumers to Ports
  
  // Set CORBA Service Ports
  addPort(m_ManipulatorCommonInterface_CommonPort);
  addPort(m_ManipulatorCommonInterface_MiddlePort);
  
  // </rtc-template>

  // <rtc-template block="bind_config">
  // Bind variables and configuration variable
  bindParameter("port_name", m_port_name, "/dev/ttyUSB0");
  bindParameter("baudrate", m_baudrate, "115200");
  // </rtc-template>

  
  return RTC::RTC_OK;
}

/*
RTC::ReturnCode_t CraneplusRTC::onFinalize()
{
  return RTC::RTC_OK;
}
*/


//RTC::ReturnCode_t CraneplusRTC::onStartup(RTC::UniqueId /*ec_id*/)
//{
//  return RTC::RTC_OK;
//}


//RTC::ReturnCode_t CraneplusRTC::onShutdown(RTC::UniqueId /*ec_id*/)
//{
//  return RTC::RTC_OK;
//}


RTC::ReturnCode_t CraneplusRTC::onActivated(RTC::UniqueId /*ec_id*/)
{
  if (!crane.OpenCOMDevice(m_port_name.c_str()))
	{
		std::cout << "OpenCOMDevice Error!" << std::endl;
	}

	crane.initArm();
	std::cout << "initArm" << std::endl;
	//サーボON
	std::cout << "Servo ON" << std::endl << std::endl;
	crane.ServoOnOff(1);

  // onActivated時にアームを初期位置に移動
  JARA_ARM::CarPosWithElbow initialPos;
  // ここでの初期座標は、Middle SVC implのm_currentCarPosの初期値と整合させる
  initialPos.carPos[0][3] = 100.0;
  initialPos.carPos[1][3] = 150.0;
  initialPos.carPos[2][3] = 150.0;
  
  // サービスポートを介してアームを絶対初期位置へ移動させる
  m_ManipulatorCommonInterface_Middle.movePTPCartesianAbs(initialPos);

  return RTC::RTC_OK;
}


RTC::ReturnCode_t CraneplusRTC::onDeactivated(RTC::UniqueId /*ec_id*/)
{
  crane.ServoOnOff(0);
	crane.CloseCOMDevice();
    return RTC::RTC_OK;
}


// onExecuteに関数を実装し、手動入力を削除し、InPortのデータを受信して動作させる
RTC::ReturnCode_t CraneplusRTC::onExecute(RTC::UniqueId /*ec_id*/)
{
    // InPort に新しいデータが来ているかチェック
    if (m_markerIdIn.isNew())
    {
        // データを読み込む
        m_markerIdIn.read();
        
        // Float32のデータ部分（マーカーID）を取得し、整数にキャスト
        // m_markerId.data は float/double 型（TimedFloatのデータ部）
        int marker_id = static_cast<int>(m_markerId.data); 
        JARA_ARM::CarPosWithElbow targetPos;

        std::cout << "\n[ROS2 Rx] Marker ID: " << marker_id << std::endl;
        std::cout << "TimeStamp: " << m_markerId.tm.sec << "[s] " << m_markerId.tm.nsec << "[ns]" << std::endl;

        // --- 受信したマーカーIDに基づく動作の実行 ---
        switch (marker_id) {
            case 1: // ID 1: グリッパー開 (100%)
                std::cout << "-> [ID 1] グリッパー開 (100%) を実行します。" << std::endl;
                m_ManipulatorCommonInterface_Middle.moveGripper(100);
                break;
                
            case 2: // ID 2: グリッパー閉 (0%)
                std::cout << "-> [ID 2] グリッパー閉 (0%) を実行します。" << std::endl;
                m_ManipulatorCommonInterface_Middle.moveGripper(0);
                break;
                
            case 3: // ID 3: アーム移動 - ホーム (X=100.0)
                std::cout << "-> [ID 3] アームをホームポジションへ移動します (X=100.0, Y=150.0, Z=150.0)。" << std::endl;
                targetPos.carPos[0][3] = 100.0; 
                targetPos.carPos[1][3] = 150.0;
                targetPos.carPos[2][3] = 150.0;
                m_ManipulatorCommonInterface_Middle.movePTPCartesianAbs(targetPos);
                break;
                
            case 4: // ID 4: アーム移動 - ライト (X=200.0)
                std::cout << "-> [ID 4] アームをライトポジションへ移動します (X=200.0)。" << std::endl;
                targetPos.carPos[0][3] = 200.0;
                targetPos.carPos[1][3] = 105.0;
                targetPos.carPos[2][3] = 120.0;
                m_ManipulatorCommonInterface_Middle.movePTPCartesianAbs(targetPos);
                break;
                
            case 5: // ID 5: アーム移動 - レフト (X=-200.0)
                std::cout << "-> [ID 5] アームをレフトポジションへ移動します (X=-200.0)。" << std::endl;
                targetPos.carPos[0][3] = -200.0;
                targetPos.carPos[1][3] = 105.0;
                targetPos.carPos[2][3] = 120.0;
                m_ManipulatorCommonInterface_Middle.movePTPCartesianAbs(targetPos);
                break;
                
            default:
                std::cout << "-> [ID " << marker_id << " ] は定義されていません。スキップします。" << std::endl;
                break;
        }
    }

    // データが来ていない場合はすぐに抜ける
    return RTC::RTC_OK;
}


//RTC::ReturnCode_t CraneplusRTC::onAborting(RTC::UniqueId /*ec_id*/)
//{
//  return RTC::RTC_OK;
//}


//RTC::ReturnCode_t CraneplusRTC::onError(RTC::UniqueId /*ec_id*/)
//{
//  return RTC::RTC_OK;
//}


//RTC::ReturnCode_t CraneplusRTC::onReset(RTC::UniqueId /*ec_id*/)
//{
//  return RTC::RTC_OK;
//}


//RTC::ReturnCode_t CraneplusRTC::onStateUpdate(RTC::UniqueId /*ec_id*/)
//{
//  return RTC::RTC_OK;
//}


//RTC::ReturnCode_t CraneplusRTC::onRateChanged(RTC::UniqueId /*ec_id*/)
//{
//  return RTC::RTC_OK;
//}



extern "C"
{
  
  void CraneplusRTCInit(RTC::Manager* manager)
  {
    coil::Properties profile(craneplusrtc_spec);
    manager->registerFactory(profile,
                             RTC::Create<CraneplusRTC>,
                             RTC::Delete<CraneplusRTC>);
  }
  
}
