package com.mirazy.navbridge;

import android.Manifest;
import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.PendingIntent;
import android.app.Service;
import android.content.ComponentName;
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

public class BridgeService extends Service {
    public static final String EXTRA_IP = "board_ip";
    private static final String CH_ID = "nav_bridge_ch";
    private static final int NOTIF_ID = 1001;

    private ScheduledExecutorService pushExec;
    private ExecutorService netExec;
    private PowerManager.WakeLock wakeLock;
    private volatile String boardIp = "192.168.88.181";
    private volatile int boardPort = 8080;
    private volatile double tempC = 0;
    private volatile boolean hasTemp = false;
    private volatile long lastTempFetch = 0L;

    private final LocationListener locListener = new LocationListener() {
        @Override public void onLocationChanged(Location loc) {
            if (loc == null) return;
            NavStore.hasGps = true;
            NavStore.lat = loc.getLatitude();
            NavStore.lon = loc.getLongitude();
            if (loc.hasSpeed()) NavStore.speedKmh = loc.getSpeed() * 3.6f;
            if (loc.hasAltitude()) NavStore.alt = (float) loc.getAltitude();
            if (loc.hasBearing() && NavStore.speedKmh > 2f) NavStore.hdg = loc.getBearing();
            NavStore.gpsText = String.format("%.5f, %.5f (车速 %.0f km/h, 海拔 %.0f m)",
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
        applyBoardAddr(boardIp);
        netExec = Executors.newFixedThreadPool(2);
        startFg("桥接准备中…");
        try {
            PowerManager pm = (PowerManager) getSystemService(Context.POWER_SERVICE);
            if (pm != null) {
                wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "navbridge:wakelock");
                wakeLock.acquire(24 * 60 * 60 * 1000L);
            }
        } catch (Throwable ignored) {}
    }

    /** 允许用户输入 192.168.88.181 / 192.168.88.181:8080 / http://192.168.88.181:8080/ 等写法 */
    private void applyBoardAddr(String raw) {
        String h = raw == null ? "" : raw.trim();
        h = h.replace("http://", "").replace("https://", "");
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
        try {
            if (intent != null && intent.getStringExtra(EXTRA_IP) != null) {
                applyBoardAddr(intent.getStringExtra(EXTRA_IP));
            }
            getSharedPreferences("navbridge", MODE_PRIVATE).edit().putString("board_ip", boardIp).apply();
            startFg("桥接运行中，目标副屏 " + boardIp + ":" + boardPort);
            startLocationUpdates();
            startPushLoop();
            NavStore.bridgeRunning = true;
            tryRebindListener();
            pingBoardOnce();
        } catch (Throwable t) {
            NavStore.lastPushMsg = "服务启动异常: " + t.getClass().getSimpleName() + " " + t.getMessage();
        }
        return START_STICKY;
    }

    private void tryRebindListener() {
        try {
            android.service.notification.NotificationListenerService.requestRebind(
                    new ComponentName(this, NavNotificationListener.class));
        } catch (Throwable ignored) {}
    }

    private void startFg(String text) {
        try {
            NotificationManager nm = (NotificationManager) getSystemService(Context.NOTIFICATION_SERVICE);
            if (Build.VERSION.SDK_INT >= 26 && nm != null) {
                NotificationChannel ch = new NotificationChannel(CH_ID, "导航桥接", NotificationManager.IMPORTANCE_LOW);
                nm.createNotificationChannel(ch);
            }
            Intent piIntent = new Intent(this, MainActivity.class);
            PendingIntent pi = PendingIntent.getActivity(this, 0, piIntent,
                    PendingIntent.FLAG_UPDATE_CURRENT | PendingIntent.FLAG_IMMUTABLE);

            Notification.Builder b = Build.VERSION.SDK_INT >= 26
                    ? new Notification.Builder(this, CH_ID) : new Notification.Builder(this);
            Notification n = b.setContentTitle("副屏导航桥接 v" + NavStore.APP_VER + " 运行中")
                    .setContentText(text)
                    .setSmallIcon(android.R.drawable.ic_menu_compass)
                    .setContentIntent(pi)
                    .setOngoing(true)
                    .build();
            if (Build.VERSION.SDK_INT >= 29) {
                try { startForeground(NOTIF_ID, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_DATA_SYNC); return; }
                catch (Throwable ignored) {}
                try { startForeground(NOTIF_ID, n); } catch (Throwable ignored) {}
            } else {
                try { startForeground(NOTIF_ID, n); } catch (Throwable ignored) {}
            }
        } catch (Throwable ignored) {}
    }

    private void startLocationUpdates() {
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            NavStore.gpsText = "未授予定位权限（地图仍会推给副屏，车速/坐标暂缺）";
            return;
        }
        try {
            LocationManager lm = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
            if (lm == null) return;
            lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000L, 0f, locListener);
            try { lm.requestLocationUpdates(LocationManager.NETWORK_PROVIDER, 2000L, 0f, locListener); } catch (Exception ignored) {}
            Location last = lm.getLastKnownLocation(LocationManager.GPS_PROVIDER);
            if (last == null) last = lm.getLastKnownLocation(LocationManager.NETWORK_PROVIDER);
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
                try { pushOnce(); }
                catch (Throwable t) {
                    NavStore.pushFail++;
                    NavStore.lastPushMsg = "推送循环异常: " + t.getClass().getSimpleName() + " " + t.getMessage();
                }
            }
        }, 0, 2, TimeUnit.SECONDS);
    }

    private void pingBoardOnce() {
        final String url = "http://" + boardIp + ":" + boardPort + "/ping";
        new Thread(new Runnable() {
            @Override public void run() {
                NavStore.lastBoardPing = BridgeService.httpGetPing(url);
            }
        }).start();
    }

    static String httpGetPing(String url) {
        long t0 = System.currentTimeMillis();
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(url).openConnection(Proxy.NO_PROXY);
            c.setConnectTimeout(4000);
            c.setReadTimeout(4000);
            int code = c.getResponseCode();
            long ms = System.currentTimeMillis() - t0;
            return code == 200 ? ("连接成功（HTTP 200，" + ms + "ms）") : ("异常 HTTP " + code);
        } catch (Exception e) {
            return "连接失败: " + e.getClass().getSimpleName() + " " + e.getMessage();
        } finally {
            if (c != null) c.disconnect();
        }
    }

    private void pushOnce() {
        updatePhoneIp();
        long now = System.currentTimeMillis();
        if (now - lastTempFetch > 10 * 60 * 1000L && NavStore.hasGps) {
            lastTempFetch = now;
            netExec.submit(new Runnable() {
                @Override public void run() { fetchTemp(); }
            });
        }

        JSONObject j = new JSONObject();
        String turn = "straight";
        int dist = 300;
        String road = "";
        String eta = "";

        NavParser.Result r = NavStore.latestNav;
        boolean navFresh = r != null && (now - r.ts < 30 * 1000L);
        if (now < NavStore.testModeUntil) {
            turn = "right";
            dist = 268;
            road = "中山二路";
        } else if (navFresh) {
            turn = r.turn; dist = r.dist;
            road = r.road != null ? r.road : "";
            eta = r.eta != null ? r.eta : "";
        } else {
            road = MvtMap.getInstance().lastNearbyRoadName;
        }

        JSONArray roads;
        try { roads = MvtMap.getInstance().buildRoadsJson(NavStore.lat, NavStore.lon, 2.2f); }
        catch (Throwable t) { roads = new JSONArray(); }

        String bodyStr = "";
        try {
            j.put("turn", turn);
            j.put("dist", dist);
            j.put("road", road.length() > 14 ? road.substring(0, 14) : road);
            if (eta.length() > 0) j.put("eta", eta);
            j.put("speed", Math.max(0, Math.round(NavStore.speedKmh)));
            j.put("alt", Math.round(NavStore.alt));
            if (hasTemp) j.put("temp", Math.round(tempC));
            j.put("hdg", ((Math.round(NavStore.hdg) % 360) + 360) % 360);
            j.put("mpp", 2.2);
            j.put("manual", false);
            j.put("route", new JSONArray());
            // 副屏单次接收缓冲为 32KB；这里把请求体严格压在 12KB 以内，防止缓冲区卡死
            roads = shrinkRoads(roads, 11500, j);
            j.put("roads", roads);
            bodyStr = j.toString();
            while (bodyStr.getBytes(StandardCharsets.UTF_8).length > 12000 && roads.length() > 2) {
                int drop = Math.max(1, roads.length() / 6);
                for (int k = 0; k < drop && roads.length() > 0; k++) roads.remove(roads.length() - 1);
                j.put("roads", roads);
                bodyStr = j.toString();
            }
        } catch (Exception ignored) {}

        String urlStr = "http://" + boardIp + ":" + boardPort + "/";
        long t0 = System.currentTimeMillis();
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(urlStr).openConnection(Proxy.NO_PROXY);
            c.setRequestMethod("POST");
            c.setConnectTimeout(3000);
            c.setReadTimeout(4000);
            c.setDoOutput(true);
            byte[] body = bodyStr.getBytes(StandardCharsets.UTF_8);
            c.setFixedLengthStreamingMode(body.length);
            c.setRequestProperty("Content-Type", "text/plain;charset=UTF-8");
            OutputStream os = c.getOutputStream();
            os.write(body);
            os.close();
            int code = c.getResponseCode();
            if (code >= 200 && code < 300) {
                NavStore.pushOk++;
                NavStore.lastPushMsg = String.format("v%s 推送成功 %dms（%dKB）→ 副屏 %s:%d · 转向=%s 距离=%d米 路名=%s（路段%d）",
                        NavStore.APP_VER, System.currentTimeMillis() - t0, body.length / 1024,
                        boardIp, boardPort, turn, dist, road.length() > 0 ? road : "(暂无)", roads.length());
            } else {
                NavStore.pushFail++;
                NavStore.lastPushMsg = "推送 HTTP " + code + "（副屏有响应但拒绝，检查固件）";
            }
        } catch (Exception e) {
            NavStore.pushFail++;
            String hint = e.getMessage() != null && e.getMessage().contains("Cleartext")
                    ? "（明文HTTP被拦截：说明装的是旧版！请卸载后装 v1.2）" : explainNetErr(e);
            NavStore.lastPushMsg = "推送失败: " + e.getClass().getSimpleName() + " " + e.getMessage() + hint;
        } finally {
            if (c != null) c.disconnect();
        }
        startFg("已推送成功 " + NavStore.pushOk + " 次 / 失败 " + NavStore.pushFail + " 次 · 最近 " + turn + " " + dist + "m " + road);
    }

    private static String explainNetErr(Exception e) {
        String m = String.valueOf(e.getMessage());
        if (e instanceof java.net.SocketTimeoutException) return " → 连接超时：多半手机与副屏不在同一 WiFi、或路由器开了 AP 隔离";
        if (m.contains("ECONNREFUSED") || m.contains("refused")) return " → 副屏 8080 端口拒绝连接（副屏没开机或固件未就绪）";
        if (m.contains("EHOSTUNREACH") || m.contains("ENETUNREACH")) return " → 网络不可达：请检查手机 WiFi 与网段";
        if (m.contains("UnknownHost")) return " → 主机名解析失败：IP 框里只填数字 IP，如 192.168.88.181";
        return "";
    }

    private static JSONArray shrinkRoads(JSONArray arr, int approxBudget, JSONObject j) {
        try {
            int keep = arr.length();
            while (keep > 4) {
                j.put("roads", sliceArray(arr, keep));
                if (j.toString().getBytes(StandardCharsets.UTF_8).length <= approxBudget) break;
                keep -= 6;
            }
            return sliceArray(arr, Math.max(0, keep));
        } catch (Exception e) {
            return arr;
        }
    }

    private static JSONArray sliceArray(JSONArray arr, int n) {
        JSONArray out = new JSONArray();
        for (int i = 0; i < n && i < arr.length(); i++) out.put(arr.opt(i));
        return out;
    }

    private static void updatePhoneIp() {
        long now = System.currentTimeMillis();
        if (now - NavStore.lastIpCheckTs < 5000) return;
        NavStore.lastIpCheckTs = now;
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
                        if (ni.getName() != null && ni.getName().startsWith("wlan")) {
                            NavStore.phoneIpv4 = ip;
                            return;
                        }
                        if (fallback.length() == 0) fallback = ip;
                    }
                }
            }
            NavStore.phoneIpv4 = fallback;
        } catch (Throwable ignored) {}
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
            JSONObject root = new JSONObject(new String(bos.toByteArray(), StandardCharsets.UTF_8));
            JSONObject cur = root.getJSONObject("current");
            tempC = cur.getDouble("temperature_2m");
            hasTemp = true;
        } catch (Exception ignored) {
        } finally {
            if (c != null) c.disconnect();
        }
    }

    @Override
    public void onDestroy() {
        NavStore.bridgeRunning = false;
        if (pushExec != null) pushExec.shutdownNow();
        if (netExec != null) netExec.shutdownNow();
        try {
            LocationManager lm = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
            if (lm != null) lm.removeUpdates(locListener);
        } catch (Exception ignored) {}
        try { if (wakeLock != null && wakeLock.isHeld()) wakeLock.release(); } catch (Throwable ignored) {}
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) { return null; }
}
