package com.mirazy.navbridge;

/** 跨服务共享的最新状态（内存 volatile，简单可靠） */
public class NavStore {
    public static final String APP_VER = "1.2";

    public static volatile NavParser.Result latestNav = null;
    public static volatile long lastAnyNotifTs = 0L;
    public static volatile String lastNotifSummary = "尚未收到高德/百度通知（请在通知使用权里允许本应用）";

    // GPS 最新值
    public static volatile boolean hasGps = false;
    public static volatile double lat = 0.0;
    public static volatile double lon = 0.0;
    public static volatile float speedKmh = 0f;
    public static volatile float alt = 0f;
    public static volatile float hdg = 0f;
    public static volatile String gpsText = "尚未获取定位";

    // 桥接运行与推送统计
    public static volatile boolean bridgeRunning = false;
    public static volatile int pushOk = 0;
    public static volatile int pushFail = 0;
    public static volatile String lastPushMsg = "桥接未启动";
    public static volatile String lastBoardPing = "未测试";

    // 测试画面推送截止时间（用于不依赖高德先验证副屏）
    public static volatile long testModeUntil = 0L;

    public static String phoneIpv4 = "";
    public static long lastIpCheckTs = 0L;
}
