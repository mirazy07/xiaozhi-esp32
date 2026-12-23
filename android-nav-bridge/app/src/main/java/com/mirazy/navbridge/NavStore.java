package com.mirazy.navbridge;

/** 跨服务共享的最新状态（内存 volatile） */
public class NavStore {
    public static final String APP_VER = "2.0";

    // 保留兼容字段（旧解析类引用，v2.0 主流程不依赖通知）
    public static volatile NavParser.Result latestNav = null;
    public static volatile long lastAnyNotifTs = 0L;
    public static volatile String lastNotifSummary = "";

    // 传输选择：ble（默认）/ wifi（备用）
    public static volatile String transport = "ble";

    // BLE 状态
    public static volatile boolean bleConnected = false;
    public static volatile boolean bleScanning = false;
    public static volatile int bleMtu = 23;
    public static volatile long bleLastHbTs = 0L;
    public static volatile long bleLastRxFrameTs = 0L;
    public static volatile String bleStatus = "未连接（点「扫描并连接副屏蓝牙」）";
    public static volatile String bleDeviceMac = "";

    // WiFi 状态
    public static volatile String lastBoardPing = "未测试";
    public static volatile String lastBoardStatusJson = "";

    // 导航会话与推送统计
    public static volatile boolean bridgeRunning = false;
    public static volatile boolean navSessionActive = false;
    public static volatile int pushOk = 0;
    public static volatile int pushFail = 0;
    public static volatile long lastPushMs = 0L;
    public static volatile String lastPushMsg = "尚未开始推送";
    public static volatile String navSummary = "尚未开始导航";

    // GPS
    public static volatile boolean hasGps = false;
    public static volatile double lat = 0.0;
    public static volatile double lon = 0.0;
    public static volatile float speedKmh = 0f;
    public static volatile float alt = 0f;
    public static volatile float hdg = 0f;
    public static volatile long lastGpsTs = 0L;
    public static volatile String gpsText = "尚未获取定位";

    public static volatile String lastAmapMsg = "高德接口：未请求";
    public static volatile String phoneIpv4 = "";

    // 测试模式截止时间（由电脑测试或内部调用使用）
    public static volatile long testModeUntil = 0L;
}
