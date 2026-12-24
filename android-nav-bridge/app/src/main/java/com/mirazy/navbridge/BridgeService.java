package com.mirazy.navbridge;

import android.Manifest;
import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.PendingIntent;
import android.app.Service;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothManager;
import android.content.Context;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.content.pm.ServiceInfo;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.os.Build;
import android.os.Bundle;
import android.os.IBinder;
import android.os.PowerManager;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.net.Proxy;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.Enumeration;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/** 前台导航服务：持有定位与推送循环，导航核心与传输解耦（BLE 主用 / WiFi 备用） */
public class BridgeService extends Service {
    public static final String EXTRA_IP = "board_ip";
    public static final String EXTRA_TRANSPORT = "transport";

    public static final String ACTION_SCAN_BT = "com.mirazy.navbridge.SCAN_BT";
    public static final String ACTION_DISCONNECT_BT = "com.mirazy.navbridge.DISCONNECT_BT";
    public static final String ACTION_SET_TRANSPORT = "com.mirazy.navbridge.SET_TRANSPORT";
    public static final String ACTION_BEGIN_SESSION = "com.mirazy.navbridge.BEGIN_SESSION";
    public static final String ACTION_STOP_SESSION = "com.mirazy.navbridge.STOP_SESSION";

    private static final String CH_ID = "nav_bridge_ch";
    private static final int NOTIF_ID = 2002;

    /** 当前激活的路线推进器（由 MainActivity 算路成功后注入，服务循环内读取） */
    public static volatile AmapNav.Tracker currentTracker = null;

    private ScheduledExecutorService pushExec;
    private ScheduledExecutorService loopCtrl;
    private ExecutorService netExec;
    private PowerManager.WakeLock wakeLock;

    private volatile String boardIp = "192.168.88.181";
    private volatile int boardPort = 8080;
    private volatile String transport = "ble";

    public static volatile BridgeService activeInstance = null;
    private BleClient bleClient;
    private volatile double tempC = 0;
    private volatile boolean hasTemp = false;
    private volatile long lastTempFetch = 0L;
    private long lastRerouteAttemptMs = 0L;

    private final LocationListener locListener = new LocationListener() {
        @Override public void onLocationChanged(Location loc) {
            if (loc == null) return;
            NavStore.hasGps = true;
            NavStore.lat = loc.getLatitude();
            NavStore.lon = loc.getLongitude();
            if (loc.hasSpeed()) NavStore.speedKmh = loc.getSpeed() * 3.6f;
            else NavStore.speedKmh = Math.max(0f, NavStore.speedKmh * 0.8f);
            if (loc.hasAltitude()) NavStore.alt = (float) loc.getAltitude();
            if (loc.hasBearing() && NavStore.speedKmh > 2f) NavStore.hdg = loc.getBearing();
            NavStore.lastGpsTs = System.currentTimeMillis();
            NavStore.gpsText = String.format(java.util.Locale.US, "%.5f, %.5f（车速 %.0f km/h，海拔 %.0f m）",
                    NavStore.lat, NavStore.lon, NavStore.speedKmh, NavStore.alt);
        }
        @Override public void onStatusChanged(String provider, int status, Bundle extras) {}
        @Override public void onProviderEnabled(String provider) {}
        @Override public void onProviderDisabled(String provider) {}
    };

    @Override
    public void onCreate() {
        super.onCreate();
        boardIp = getSharedPreferences("navbridge", MODE_PRIVATE).getString("board_ip", "192.168.88.181");
        transport = getSharedPreferences("navbridge", MODE_PRIVATE).getString("transport", "ble");
        NavStore.transport = transport;
        applyBoardAddr(boardIp);
        netExec = Executors.newFixedThreadPool(2);
        activeInstance = this;
        startFg("副屏导航服务运行中");
        try {
            PowerManager pm = (PowerManager) getSystemService(Context.POWER_SERVICE);
            if (pm != null) {
                wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "navbridge:nav");
                wakeLock.acquire(24 * 60 * 60 * 1000L);
            }
        } catch (Throwable ignored) {}
        ensureBleClient();
    }

    public void kickBleScan() {
        transport = "ble";
        NavStore.transport = "ble";
        try { startFg("正在扫描/连接副屏蓝牙"); } catch (Throwable ignored) {}
        ensureBleClient();
        if (bleClient != null) bleClient.forceRescan();
    }

    private void ensureBleClient() {
        if (bleClient == null) {
            try { bleClient = new BleClient(this); } catch (Throwable t) {
                NavStore.bleStatus = "蓝牙初始化失败: " + t.getMessage();
            }
        }
    }

    private void applyBoardAddr(String raw) {
        String h = raw == null ? "" : raw.trim().replace("http://", "").replace("https://", "");
        int slash = h.indexOf('/');
        if (slash >= 0) h = h.substring(0, slash);
        int port = 8080;
        int colon = h.indexOf(':');
        if (colon >= 0) {
            try { port = Integer.parseInt(h.substring(colon + 1).trim()); } catch (Exception ignored) {}
            h = h.substring(0, colon);
        }
        if (h.length() == 0) h = "192.168.88.181";
        boardIp = h;
        boardPort = port;
    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        String action = intent != null ? intent.getAction() : null;
        try {
            if (intent != null && intent.getStringExtra(EXTRA_IP) != null) {
                applyBoardAddr(intent.getStringExtra(EXTRA_IP));
                getSharedPreferences("navbridge", MODE_PRIVATE).edit().putString("board_ip", boardIp).apply();
            }
            if (intent != null && intent.getStringExtra(EXTRA_TRANSPORT) != null) {
                transport = intent.getStringExtra(EXTRA_TRANSPORT);
            }
            NavStore.transport = transport;
            getSharedPreferences("navbridge", MODE_PRIVATE).edit().putString("transport", transport).apply();

            if (ACTION_SCAN_BT.equals(action)) {
                kickBleScan();
                return START_STICKY;
            }
            if (ACTION_DISCONNECT_BT.equals(action)) {
                if (bleClient != null) bleClient.disconnectNow();
                return START_STICKY;
            }
            if (ACTION_SET_TRANSPORT.equals(action)) {
                if ("ble".equals(transport)) {
                    ensureBleClient();
                    if (bleClient != null) bleClient.startAutoConnect();
                }
                return START_STICKY;
            }
            if (ACTION_STOP_SESSION.equals(action)) {
                stopSessionAndExit();
                return START_NOT_STICKY;
            }

            // 默认与 ACTION_BEGIN_SESSION：开启导航会话
            startFg("导航服务运行中 · 通道 " + ("ble".equals(transport) ? "BLE 蓝牙" : "WiFi"));
            startLocationUpdates();
            NavStore.bridgeRunning = true;
            NavStore.navSessionActive = true;
            if ("ble".equals(transport)) {
                ensureBleClient();
                if (bleClient != null) bleClient.startAutoConnect();
            }
            startPushLoop();
        } catch (Throwable t) {
            NavStore.lastPushMsg = "服务异常: " + t.getClass().getSimpleName() + " " + t.getMessage();
        }
        return START_STICKY;
    }

    private void stopSessionAndExit() {
        try {
            byte[] stopSnap = BleProtocol.packSnapshot("straight", 0, 0, 0, 0, false, 0f, 2.2f, "", true);
            if (bleClient != null && bleClient.isReady()) bleClient.sendSnapshot(stopSnap);
        } catch (Throwable ignored) {}
        try {
            postWifiStop();
        } catch (Throwable ignored) {}

        NavStore.navSessionActive = false;
        NavStore.bridgeRunning = false;
        NavStore.lastPushMsg = "导航已结束（已通知副屏回横屏主页）";
        if (pushExec != null) { pushExec.shutdownNow(); pushExec = null; }
        currentTracker = null;
        if (bleClient != null) { bleClient.shutdown(); bleClient = null; }
        try {
            LocationManager lm = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
            if (lm != null) lm.removeUpdates(locListener);
        } catch (Throwable ignored) {}
        try { stopForeground(true); } catch (Throwable ignored) {}
        stopSelf();
    }

    private void startFg(String text) {
        try {
            NotificationManager nm = (NotificationManager) getSystemService(Context.NOTIFICATION_SERVICE);
            if (Build.VERSION.SDK_INT >= 26 && nm != null) {
                nm.createNotificationChannel(new NotificationChannel(CH_ID, "导航推送", NotificationManager.IMPORTANCE_LOW));
            }
            Intent piIntent = new Intent(this, MainActivity.class);
            PendingIntent pi = PendingIntent.getActivity(this, 0, piIntent,
                    PendingIntent.FLAG_UPDATE_CURRENT | PendingIntent.FLAG_IMMUTABLE);
            Notification.Builder b = Build.VERSION.SDK_INT >= 26
                    ? new Notification.Builder(this, CH_ID) : new Notification.Builder(this);
            Notification n = b.setContentTitle("副屏导航 v" + NavStore.APP_VER)
                    .setContentText(text)
                    .setSmallIcon(android.R.drawable.ic_menu_compass)
                    .setContentIntent(pi)
                    .setOngoing(true)
                    .build();
            if (Build.VERSION.SDK_INT >= 29) {
                try { startForeground(NOTIF_ID, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_DATA_SYNC); return; } catch (Throwable ignored) {}
            }
            try { startForeground(NOTIF_ID, n); } catch (Throwable ignored) {}
        } catch (Throwable ignored) {}
    }

    private void startLocationUpdates() {
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            NavStore.gpsText = "未授予定位权限（无法实时导航推进）";
            return;
        }
        try {
            LocationManager lm = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
            if (lm == null) return;
            lm.removeUpdates(locListener);
            lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000L, 0f, locListener);
            try { lm.requestLocationUpdates(LocationManager.NETWORK_PROVIDER, 2000L, 0f, locListener); } catch (Exception ignored) {}
            Location last = lm.getLastKnownLocation(LocationManager.GPS_PROVIDER);
            if (last == null || lm.getLastKnownLocation(LocationManager.NETWORK_PROVIDER) != null
                    && (last.getTime() < lm.getLastKnownLocation(LocationManager.NETWORK_PROVIDER).getTime())) {
                Location nl = lm.getLastKnownLocation(LocationManager.NETWORK_PROVIDER);
                if (nl != null) last = nl;
            }
            if (last != null) locListener.onLocationChanged(last);
        } catch (Throwable t) {
            NavStore.gpsText = "定位启动失败: " + t.getMessage();
        }
    }

    private void startPushLoop() {
        if (pushExec != null) pushExec.shutdownNow();
        pushExec = Executors.newSingleThreadScheduledExecutor();
        pushExec.scheduleWithFixedDelay(new Runnable() {
            @Override public void run() {
                try { tickPush(); }
                catch (Throwable t) {
                    NavStore.lastPushMsg = "推送异常: " + t.getClass().getSimpleName() + " " + t.getMessage();
                }
            }
        }, 0, 1, TimeUnit.SECONDS);
    }

    private int tickCounter = 0;

    private void tickPush() {
        tickCounter++;
        updatePhoneIp();

        long now = System.currentTimeMillis();
        if (now - lastTempFetch > 10 * 60 * 1000L && NavStore.hasGps) {
            lastTempFetch = now;
            netExec.submit(new Runnable() {
                @Override public void run() { fetchTemp(); }
            });
        }

        AmapNav.Tracker tr = currentTracker;
        String turn = "straight";
        int dist = 300;
        String road = "";
        String eta = "";
        float hdg = NavStore.hdg;
        int[] routeXY = new int[0];
        int routePairs = 0;

        if (tr != null && tr.plan != null) {
            if (!NavStore.hasGps) {
                NavStore.navSummary = "已规划路线到「" + tr.plan.name + "」，正在等待手机 GPS 定位信号…";
                return;
            }
            // GPS 是否带有效方向：用 speed 或 hdg 判断
            boolean hasBearing = NavStore.speedKmh > 2f;
            AmapNav.Tracker.Out out = tr.update(NavStore.lat, NavStore.lon, NavStore.hdg, hasBearing, NavStore.speedKmh);
            turn = out.turn;
            dist = out.dist;
            road = out.road != null ? out.road : "";
            eta = out.eta != null ? out.eta : "";
            hdg = out.hdg;
            routeXY = out.xy;
            routePairs = out.pairCount;
            NavStore.navSummary = String.format(java.util.Locale.US,
                    "路线「%s」· 已走 %.0fkm / 全程 %.1fkm · 剩余 %d 米 · 下一动作：%s %d米%s%s%s · 偏航重算 %d 次%s",
                    tr.plan.name, out.progressM / 1000.0, tr.plan.totalM / 1000.0,
                    (int) out.remainingM, turnCn(turn), dist,
                    road.length() > 0 ? " · " + road : "", out.arrived ? " · 即将到达" : "",
                    tr.rerouteCount, out.crossTrackM > 40 ? " · 当前离路线 " + (int) out.crossTrackM + "m" : "");

            if (out.crossTrackM > 48.0 && tr.offRouteCount >= 5 && now - lastRerouteAttemptMs > 45000L) {
                lastRerouteAttemptMs = now;
                triggerReroute(tr);
            }
        } else {
            return; // 没有激活路线时不空推
        }

        // 周边道路本地内存裁剪（每 2 秒重裁一次，瓦片下载后台异步；让底图连续跟随骑手不漂移）
        JSONArray roadsJson = new JSONArray();
        if (tickCounter == 1 || tickCounter % 2 == 0 || "wifi".equals(transport)) {
            try { roadsJson = MvtMap.getInstance().buildRoadsJson(NavStore.lat, NavStore.lon, 2.2f); }
            catch (Throwable ignored) {}
        } else {
            try { roadsJson = MvtMap.getInstance().buildRoadsJson(NavStore.lat, NavStore.lon, 2.2f); }
            catch (Throwable ignored) {}
        }

        long t0 = System.currentTimeMillis();
        if ("wifi".equals(transport)) {
            pushWifi(turn, dist, road, eta, hdg, routeXY, routePairs, roadsJson, t0);
        } else {
            pushBle(turn, dist, road, eta, hdg, routeXY, routePairs, roadsJson, t0);
        }

        String modeLabel = "ble".equals(transport) ? "BLE蓝牙" : "WiFi";
        startFg(modeLabel + " · 已推送 " + NavStore.pushOk + " 次 · " + turn + " " + dist + "m");
    }

    private void pushBle(String turn, int dist, String road, String eta, float hdg,
                         int[] routeXY, int routePairs, JSONArray roadsJson, long t0) {
        if (bleClient == null || !bleClient.isReady()) {
            NavStore.lastPushMsg = "等待蓝牙连接副屏 Nav35B…（连接后自动下发，当前无需操作）";
            return;
        }
        try {
            bleClient.sendSnapshot(BleProtocol.packSnapshot(turn, dist, (int) Math.round(NavStore.speedKmh),
                    (int) Math.round(NavStore.alt), (int) Math.round(tempC), hasTemp, hdg, 2.2f, road, false));
            bleClient.sendRoute(BleProtocol.packRoute(routeXY, routePairs, hdg, 2.2f));
            byte[] mapBin = BleProtocol.packMapScene(roadsJson);
            bleClient.sendMapScene(mapBin);

            NavStore.pushOk++;
            NavStore.lastPushMs = System.currentTimeMillis() - t0;
            NavStore.lastPushMsg = String.format(java.util.Locale.US,
                    "BLE 已下发投影（累计成功 %d / 失败 %d）· MTU %d · 白线 %d 点 · 周边路 %d 条 · 地图包 %dB",
                    NavStore.pushOk, NavStore.pushFail, NavStore.bleMtu, routePairs,
                    countValidRoads(roadsJson), mapBin.length);
        } catch (Throwable t) {
            NavStore.pushFail++;
            NavStore.lastPushMsg = "BLE 下发异常: " + t.getMessage();
        }
    }

    private static int countValidRoads(JSONArray roadsJson) {
        int c = 0;
        for (int i = 0; i < roadsJson.length(); i++) {
            JSONArray p = roadsJson.optJSONObject(i) != null ? roadsJson.optJSONObject(i).optJSONArray("p") : null;
            if (p != null && p.length() >= 4) c++;
        }
        return c;
    }

    private void pushWifi(String turn, int dist, String road, String eta, float hdg,
                          int[] routeXY, int routePairs, JSONArray roadsJson, long t0) {
        try {
            JSONObject j = new JSONObject();
            j.put("turn", turn);
            j.put("dist", dist);
            j.put("road", road);
            if (eta.length() > 0) j.put("eta", eta);
            j.put("speed", Math.max(0, Math.round(NavStore.speedKmh)));
            j.put("alt", Math.round(NavStore.alt));
            if (hasTemp) j.put("temp", Math.round(tempC));
            j.put("hdg", ((Math.round(hdg) % 360) + 360) % 360);
            j.put("mpp", 2.2);
            j.put("manual", false);

            JSONArray routeArr = new JSONArray();
            for (int v : routeXY) routeArr.put(v); // 扁平 [dx1,dy1,...]
            j.put("route", routeArr);

            // 固件接收缓冲 32KB，这里把扁平道路裁剪到 12KB 以内
            int keep = roadsJson.length();
            while (keep > 4) {
                j.put("roads", sliceRoads(roadsJson, keep));
                if (j.toString().getBytes(StandardCharsets.UTF_8).length <= 11500) break;
                keep -= 4;
            }
            JSONArray sendRoads = sliceRoads(roadsJson, Math.max(0, keep));
            j.put("roads", sendRoads);

            byte[] body = j.toString().getBytes(StandardCharsets.UTF_8);
            HttpURLConnection c = null;
            try {
                c = (HttpURLConnection) new URL("http://" + boardIp + ":" + boardPort + "/").openConnection(Proxy.NO_PROXY);
                c.setRequestMethod("POST");
                c.setConnectTimeout(2500);
                c.setReadTimeout(3500);
                c.setDoOutput(true);
                c.setFixedLengthStreamingMode(body.length);
                c.setRequestProperty("Content-Type", "text/plain;charset=UTF-8");
                OutputStream os = c.getOutputStream();
                os.write(body);
                os.close();
                int code = c.getResponseCode();
                if (code >= 200 && code < 300) {
                    NavStore.pushOk++;
                    NavStore.lastPushMs = System.currentTimeMillis() - t0;
                    NavStore.lastPushMsg = String.format(java.util.Locale.US,
                            "WiFi 推送成功（%dms，%dKB）· 累计 %d 成 / %d 败 · 白线 %d 点 · 周边路 %d 条",
                            System.currentTimeMillis() - t0, body.length / 1024, NavStore.pushOk, NavStore.pushFail,
                            routePairs, countValidRoads(sendRoads));
                } else {
                    NavStore.pushFail++;
                    NavStore.lastPushMsg = "WiFi 推送 HTTP " + code;
                }
            } finally {
                if (c != null) c.disconnect();
            }
        } catch (Exception e) {
            NavStore.pushFail++;
            NavStore.lastPushMsg = "WiFi 推送失败: " + e.getClass().getSimpleName() + " " + e.getMessage() + "（确认手机与副屏同一 WiFi）";
        }
    }

    private static JSONArray sliceRoads(JSONArray arr, int n) {
        JSONArray out = new JSONArray();
        for (int i = 0; i < n && i < arr.length(); i++) out.put(arr.opt(i));
        return out;
    }

    private void postWifiStop() {
        netExec.submit(new Runnable() {
            @Override public void run() {
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL("http://" + boardIp + ":" + boardPort + "/stop").openConnection(Proxy.NO_PROXY);
                    c.setConnectTimeout(2000);
                    c.setReadTimeout(2000);
                    c.getResponseCode();
                } catch (Exception ignored) {
                } finally {
                    if (c != null) c.disconnect();
                }
            }
        });
    }

    private void triggerReroute(final AmapNav.Tracker oldTr) {
        final String key = getSharedPreferences("navbridge", MODE_PRIVATE).getString("amap_key", "").trim();
        if (key.length() == 0 || oldTr.plan == null) return;
        // 从当前规划路线终点反推 GCJ 目标点
        int n = oldTr.plan.lons.length;
        if (n < 2) return;
        final double lastWgsLon = oldTr.plan.lons[n - 1], lastWgsLat = oldTr.plan.lats[n - 1];
        final double[] destGcj = ChinaCoord.wgsToGcj(lastWgsLon, lastWgsLat);
        final double oLat = NavStore.lat, oLon = NavStore.lon;
        netExec.submit(new Runnable() {
            @Override public void run() {
                try {
                    AmapNav.Tracker cur = currentTracker;
                    if (cur != oldTr) return;
                    AmapNav.RoutePlan np = AmapNav.planRoute(key, oldTr.plan.mode, oLat, oLon,
                            destGcj[0], destGcj[1], oldTr.plan.name);
                    AmapNav.Tracker nt = new AmapNav.Tracker(np);
                    nt.rerouteCount = oldTr.rerouteCount + 1;
                    currentTracker = nt;
                    NavStore.lastAmapMsg = "偏航已自动重算新路线（第 " + nt.rerouteCount + " 次）";
                } catch (Exception e) {
                    NavStore.lastAmapMsg = "偏航重算失败: " + e.getMessage();
                }
            }
        });
    }

    private void fetchTemp() {
        HttpURLConnection c = null;
        try {
            String u = "https://api.open-meteo.com/v1/forecast?latitude=" + NavStore.lat + "&longitude=" + NavStore.lon + "&current=temperature_2m";
            c = (HttpURLConnection) new URL(u).openConnection(Proxy.NO_PROXY);
            c.setConnectTimeout(6000);
            c.setReadTimeout(6000);
            InputStream in = c.getInputStream();
            ByteArrayOutputStream bos = new ByteArrayOutputStream();
            byte[] buf = new byte[4096];
            int r;
            while ((r = in.read(buf)) != -1) bos.write(buf, 0, r);
            in.close();
            tempC = new JSONObject(new String(bos.toByteArray(), StandardCharsets.UTF_8))
                    .getJSONObject("current").getDouble("temperature_2m");
            hasTemp = true;
        } catch (Exception ignored) {
        } finally {
            if (c != null) c.disconnect();
        }
    }

    private static String turnCn(String t) {
        if ("left".equals(t)) return "左转";
        if ("right".equals(t)) return "右转";
        if ("uturn".equals(t)) return "掉头";
        if ("arrive".equals(t)) return "到达";
        return "直行";
    }

    private static void updatePhoneIp() {
        long now = System.currentTimeMillis();
        try {
            Enumeration<NetworkInterface> ifs = NetworkInterface.getNetworkInterfaces();
            String fallback = "";
            while (ifs != null && ifs.hasMoreElements()) {
                NetworkInterface ni = ifs.nextElement();
                if (ni.isLoopback() || !ni.isUp()) continue;
                Enumeration<InetAddress> addrs = ni.getInetAddresses();
                while (addrs.hasMoreElements()) {
                    InetAddress a = addrs.nextElement();
                    if (a instanceof Inet4Address && !a.isLoopbackAddress()) {
                        String ip = a.getHostAddress();
                        if (ni.getName() != null && ni.getName().startsWith("wlan")) { NavStore.phoneIpv4 = ip; return; }
                        if (fallback.length() == 0) fallback = ip;
                    }
                }
            }
            if (fallback.length() > 0) NavStore.phoneIpv4 = fallback;
        } catch (Throwable ignored) {}
    }

    @Override
    public void onDestroy() {
        if (activeInstance == this) activeInstance = null;
        NavStore.bridgeRunning = false;
        if (pushExec != null) pushExec.shutdownNow();
        if (loopCtrl != null) loopCtrl.shutdownNow();
        if (netExec != null) netExec.shutdownNow();
        try {
            LocationManager lm = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
            if (lm != null) lm.removeUpdates(locListener);
        } catch (Exception ignored) {}
        try { if (bleClient != null) { bleClient.shutdown(); bleClient = null; } } catch (Throwable ignored) {}
        try { if (wakeLock != null && wakeLock.isHeld()) wakeLock.release(); } catch (Throwable ignored) {}
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) { return null; }
}
