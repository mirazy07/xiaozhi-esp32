package com.mirazy.navbridge;

import android.Manifest;
import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.PendingIntent;
import android.app.Service;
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

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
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
    private volatile double tempC = 0;
    private volatile boolean hasTemp = false;
    private volatile long lastTempFetch = 0L;
    private volatile long lastFixTs = 0L;

    private final LocationListener locListener = new LocationListener() {
        @Override public void onLocationChanged(Location loc) {
            if (loc == null) return;
            NavStore.hasGps = true;
            NavStore.lat = loc.getLatitude();
            NavStore.lon = loc.getLongitude();
            if (loc.hasSpeed()) NavStore.speedKmh = loc.getSpeed() * 3.6f;
            if (loc.hasAltitude()) NavStore.alt = (float) loc.getAltitude();
            if (loc.hasBearing() && NavStore.speedKmh > 2f) NavStore.hdg = loc.getBearing();
            lastFixTs = System.currentTimeMillis();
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
        netExec = Executors.newFixedThreadPool(2);
        startFg("桥接准备中…");
        PowerManager pm = (PowerManager) getSystemService(Context.POWER_SERVICE);
        if (pm != null) {
            wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "navbridge:wakelock");
            wakeLock.acquire(24 * 60 * 60 * 1000L);
        }
    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        if (intent != null && intent.getStringExtra(EXTRA_IP) != null) {
            boardIp = intent.getStringExtra(EXTRA_IP).trim();
        }
        getSharedPreferences("navbridge", MODE_PRIVATE).edit().putString("board_ip", boardIp).apply();
        startFg("桥接运行中，目标副屏 " + boardIp + ":8080");
        startLocationUpdates();
        startPushLoop();
        NavStore.bridgeRunning = true;
        return START_STICKY;
    }

    private void startFg(String text) {
        NotificationManager nm = (NotificationManager) getSystemService(Context.NOTIFICATION_SERVICE);
        if (Build.VERSION.SDK_INT >= 26 && nm != null) {
            NotificationChannel ch = new NotificationChannel(CH_ID, "导航桥接", NotificationManager.IMPORTANCE_LOW);
            nm.createNotificationChannel(ch);
        }
        Intent piIntent = new Intent(this, MainActivity.class);
        PendingIntent pi = PendingIntent.getActivity(this, 0, piIntent, PendingIntent.FLAG_UPDATE_CURRENT | PendingIntent.FLAG_IMMUTABLE);

        Notification.Builder b = Build.VERSION.SDK_INT >= 26 ? new Notification.Builder(this, CH_ID) : new Notification.Builder(this);
        Notification n = b.setContentTitle("副屏导航桥接运行中")
                .setContentText(text)
                .setSmallIcon(android.R.drawable.ic_menu_compass)
                .setContentIntent(pi)
                .setOngoing(true)
                .build();
        if (Build.VERSION.SDK_INT >= 29) {
            try { startForeground(NOTIF_ID, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION); }
            catch (Exception e) { startForeground(NOTIF_ID, n); }
        } else {
            startForeground(NOTIF_ID, n);
        }
    }

    private void startLocationUpdates() {
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            NavStore.gpsText = "未授予定位权限，请在主界面点击「授予权限」";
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
                try { pushOnce(); } catch (Throwable ignored) {}
            }
        }, 0, 2, TimeUnit.SECONDS);
    }

    private void pushOnce() {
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
        if (navFresh) {
            turn = r.turn; dist = r.dist;
            road = r.road != null ? r.road : "";
            eta = r.eta != null ? r.eta : "";
        } else {
            // 没有最近转向通知时，也用周边最近路名（让路名条不空）
            road = MvtMap.getInstance().lastNearbyRoadName;
        }
        // 英文代码更稳妥匹配 turn_index（固件同时认英文与中文）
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
            j.put("roads", MvtMap.getInstance().buildRoadsJson(NavStore.lat, NavStore.lon, 2.2f));
            j.put("route", new org.json.JSONArray());
        } catch (Exception ignored) {}

        String urlStr = "http://" + boardIp + ":8080/";
        long t0 = System.currentTimeMillis();
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(urlStr).openConnection();
            c.setRequestMethod("POST");
            c.setConnectTimeout(3000);
            c.setReadTimeout(4000);
            c.setDoOutput(true);
            c.setRequestProperty("Content-Type", "text/plain;charset=UTF-8");
            byte[] body = j.toString().getBytes(StandardCharsets.UTF_8);
            OutputStream os = c.getOutputStream();
            os.write(body);
            os.close();
            int code = c.getResponseCode();
            if (code >= 200 && code < 300) {
                NavStore.pushOk++;
                NavStore.lastPushMsg = String.format("成功 %dms（%dKB）→ 高德/百度转向=%s 距离=%d米 路名=%s",
                        System.currentTimeMillis() - t0, body.length / 1024, turn, dist, road);
            } else {
                NavStore.pushFail++;
                NavStore.lastPushMsg = "推送 HTTP " + code;
            }
        } catch (Exception e) {
            NavStore.pushFail++;
            NavStore.lastPushMsg = "推送失败: " + e.getClass().getSimpleName() + " " + e.getMessage();
        } finally {
            if (c != null) c.disconnect();
        }
        startFg(NavStore.latestNav != null ? "最近：" + turn + " " + dist + "m " + road : "桥接中 · 已推送成功 " + NavStore.pushOk + " 次");
    }

    private void fetchTemp() {
        HttpURLConnection c = null;
        try {
            String u = "https://api.open-meteo.com/v1/forecast?latitude=" + NavStore.lat + "&longitude=" + NavStore.lon + "&current=temperature_2m";
            c = (HttpURLConnection) new URL(u).openConnection();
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
        if (wakeLock != null && wakeLock.isHeld()) wakeLock.release();
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) { return null; }
}
