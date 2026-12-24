package com.mirazy.navbridge;

import android.Manifest;
import android.app.Activity;
import android.bluetooth.BluetoothAdapter;
import android.content.Context;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.provider.Settings;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.net.HttpURLConnection;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.net.Proxy;
import java.net.URL;
import java.util.Enumeration;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

public class MainActivity extends Activity {
    private SharedPreferences sp;
    private EditText ipInput, keyInput, destInput;
    private LinearLayout poisBox;
    private TextView statusText, selectedPoiText;
    private Button btnBle, btnWifi, btnBike, btnCar, btnWalk;

    private String mode = "bike";
    private AmapNav.Poi selectedPoi = null;
    private volatile boolean busy = false;
    private final Handler uiHandler = new Handler(Looper.getMainLooper());

    private final Runnable ticker = new Runnable() {
        @Override public void run() {
            refreshStatus();
            uiHandler.postDelayed(this, 1500);
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        sp = getSharedPreferences("navbridge", MODE_PRIVATE);
        mode = sp.getString("mode", "bike");

        ScrollView sv = new ScrollView(this);
        sv.setBackgroundColor(Color.rgb(244, 246, 250));
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        int pad = dp(16);
        root.setPadding(pad, pad, pad, pad);
        sv.addView(root);
        setContentView(sv);

        TextView title = new TextView(this);
        title.setText("副屏导航 v" + NavStore.APP_VER);
        title.setTextSize(24);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        title.setTextColor(Color.rgb(18, 28, 42));
        root.addView(title);

        TextView sub = new TextView(this);
        sub.setText("与 MOTO GPS 同源架构：手机定位 + 高德官方算路 → 裁剪显示投影直推副屏。副屏只画白色路线、转向与道路，不算路。");
        sub.setTextSize(13);
        sub.setTextColor(Color.rgb(80, 90, 105));
        sub.setPadding(0, dp(6), 0, dp(6));
        root.addView(sub);

        // ① 通道与副屏连接
        root.addView(sectionTitle("① 连接副屏（默认蓝牙直推，不受家里 WiFi 限制）"));

        LinearLayout chRow = new LinearLayout(this);
        chRow.setOrientation(LinearLayout.HORIZONTAL);
        btnBle = mkBtn("蓝牙 BLE（主用）", Color.rgb(31, 111, 235), 14);
        btnWifi = mkBtn("WiFi（备用）", Color.rgb(130, 140, 155), 14);
        LinearLayout.LayoutParams half = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1);
        half.rightMargin = dp(6);
        chRow.addView(btnBle, half);
        LinearLayout.LayoutParams half2 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1);
        half2.leftMargin = dp(6);
        chRow.addView(btnWifi, half2);
        root.addView(chRow);

        btnBle.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { setTransport("ble"); }
        });
        btnWifi.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { setTransport("wifi"); }
        });

        LinearLayout btRow = new LinearLayout(this);
        btRow.setOrientation(LinearLayout.HORIZONTAL);
        Button bScan = mkBtn("扫描并连接副屏蓝牙", Color.rgb(44, 62, 90), 14);
        LinearLayout.LayoutParams br1 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 2);
        br1.rightMargin = dp(6);
        btRow.addView(bScan, br1);
        Button bDisc = mkBtn("断开蓝牙", Color.rgb(120, 128, 140), 14);
        btRow.addView(bDisc, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1));
        root.addView(btRow);

        bScan.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { startBleFlow(); }
        });
        bDisc.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { sendServiceAction(BridgeService.ACTION_DISCONNECT_BT, null, false); }
        });

        LinearLayout ipRow = new LinearLayout(this);
        ipRow.setOrientation(LinearLayout.HORIZONTAL);
        ipRow.setGravity(Gravity.CENTER_VERTICAL);
        ipInput = new EditText(this);
        ipInput.setHint("WiFi 备用时的副屏 IP");
        ipInput.setSingleLine(true);
        ipInput.setText(sp.getString("board_ip", "192.168.88.181"));
        ipRow.addView(ipInput, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1));
        Button bPing = mkBtn("测副屏 WiFi", Color.rgb(31, 111, 235), 14);
        LinearLayout.LayoutParams plp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        plp.leftMargin = dp(8);
        plp.topMargin = 0;
        bPing.setLayoutParams(plp);
        ipRow.addView(bPing);
        root.addView(ipRow);
        bPing.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { pingBoardStatus(); }
        });

        // ② 高德 Key
        root.addView(sectionTitle("② 填入你的高德「Web服务」Key（只存手机本地）"));
        keyInput = new EditText(this);
        keyInput.setHint("粘贴 Key（32位字符）");
        keyInput.setSingleLine(true);
        keyInput.setText(sp.getString("amap_key", ""));
        root.addView(keyInput);

        LinearLayout kRow = new LinearLayout(this);
        Button bSaveKey = mkBtn("保存 Key", Color.rgb(44, 62, 90), 14);
        kRow.addView(bSaveKey);
        kRow.addView(mkBtn("权限与省电设置", Color.rgb(44, 62, 90), 14), new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1));
        View permBtn = kRow.getChildAt(1);
        permBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openPermAndBattery(); }
        });
        LinearLayout.LayoutParams ksp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1);
        ksp.leftMargin = dp(8);
        kRow.getChildAt(0).setLayoutParams(ksp);
        LinearLayout.LayoutParams klp = (LinearLayout.LayoutParams) bSaveKey.getLayoutParams();
        bSaveKey.setLayoutParams(ksp);
        root.addView(kRow);
        bSaveKey.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                sp.edit().putString("amap_key", keyInput.getText().toString().trim()).apply();
                Toast.makeText(MainActivity.this, "Key 已保存到本机", Toast.LENGTH_SHORT).show();
            }
        });

        TextView kHelp = new TextView(this);
        kHelp.setText("免费申请：电脑打开 lbs.amap.com → 控制台 → 应用管理 → 创建应用 → 添加 Key → 服务平台选「Web服务」。注意不要选成「Web端(JS API)」或「Android平台」。");
        kHelp.setTextSize(12);
        kHelp.setTextColor(Color.rgb(95, 105, 120));
        kHelp.setPadding(0, dp(4), 0, dp(4));
        root.addView(kHelp);

        // ③ 目的地与开始导航
        root.addView(sectionTitle("③ 搜目的地，一键推送导航到副屏"));

        LinearLayout mRow = new LinearLayout(this);
        btnBike = mkBtn("骑行/电动车", Color.rgb(44, 62, 90), 14);
        btnCar = mkBtn("驾车", Color.rgb(44, 62, 90), 14);
        btnWalk = mkBtn("步行", Color.rgb(44, 62, 90), 14);
        mRow.addView(btnBike, weightLp());
        mRow.addView(btnCar, weightLp());
        mRow.addView(btnWalk, weightLp());
        root.addView(mRow);
        refreshModeButtons();
        btnBike.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setMode("bike"); } });
        btnCar.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setMode("car"); } });
        btnWalk.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setMode("walk"); } });

        LinearLayout dRow = new LinearLayout(this);
        dRow.setOrientation(LinearLayout.HORIZONTAL);
        dRow.setGravity(Gravity.CENTER_VERTICAL);
        destInput = new EditText(this);
        destInput.setHint("目的地名称，如：广州塔");
        destInput.setSingleLine(true);
        dRow.addView(destInput, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1));
        Button bSearch = mkBtn("搜索地点", Color.rgb(31, 111, 235), 14);
        LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        slp.leftMargin = dp(8);
        slp.topMargin = 0;
        bSearch.setLayoutParams(slp);
        dRow.addView(bSearch);
        root.addView(dRow);
        bSearch.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { searchPoiAsync(); }
        });

        selectedPoiText = new TextView(this);
        selectedPoiText.setTextSize(14);
        selectedPoiText.setTypeface(Typeface.DEFAULT_BOLD);
        selectedPoiText.setTextColor(Color.rgb(20, 120, 70));
        selectedPoiText.setPadding(0, dp(6), 0, dp(2));
        root.addView(selectedPoiText);

        poisBox = new LinearLayout(this);
        poisBox.setOrientation(LinearLayout.VERTICAL);
        root.addView(poisBox);

        Button bStart = mkBtn("开始导航（推送白线与转向到副屏）", Color.rgb(26, 127, 75), 17);
        root.addView(bStart);
        bStart.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { startNavAsync(); }
        });

        Button bStop = mkBtn("结束导航（副屏回横屏照片主页）", Color.rgb(176, 48, 44), 15);
        root.addView(bStop);
        bStop.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                sendServiceAction(BridgeService.ACTION_STOP_SESSION, null, false);
                Toast.makeText(MainActivity.this, "已结束导航，副屏约 2 秒内退回横屏主页", Toast.LENGTH_SHORT).show();
            }
        });

        statusText = new TextView(this);
        statusText.setTextSize(13);
        statusText.setTextColor(Color.rgb(25, 35, 50));
        statusText.setBackgroundColor(Color.WHITE);
        statusText.setPadding(dp(14), dp(14), dp(14), dp(14));
        LinearLayout.LayoutParams stlp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        stlp.topMargin = dp(14);
        root.addView(statusText, stlp);

        requestPermissionsIfNeeded();
        setTransport(sp.getString("transport", "ble"));
    }

    private LinearLayout.LayoutParams weightLp() {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1);
        lp.leftMargin = dp(3);
        lp.rightMargin = dp(3);
        return lp;
    }

    private TextView sectionTitle(String s) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(15);
        t.setTypeface(Typeface.DEFAULT_BOLD);
        t.setTextColor(Color.rgb(20, 30, 45));
        t.setPadding(0, dp(14), 0, dp(2));
        return t;
    }

    private Button mkBtn(String text, int color, int textSize) {
        Button b = new Button(this);
        b.setText(text);
        b.setTextSize(textSize);
        b.setTextColor(Color.WHITE);
        b.setAllCaps(false);
        b.setMinHeight(dp(44));
        GradientDrawable gd = new GradientDrawable();
        gd.setColor(color);
        gd.setCornerRadius(dp(10));
        b.setBackground(gd);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.topMargin = dp(8);
        b.setLayoutParams(lp);
        return b;
    }

    private void recolorButton(Button b, String text, int color) {
        b.setText(text);
        GradientDrawable gd = new GradientDrawable();
        gd.setColor(color);
        gd.setCornerRadius(dp(10));
        b.setBackground(gd);
    }

    private void setTransport(String tr) {
        NavStore.transport = tr;
        sp.edit().putString("transport", tr).apply();
        recolorButton(btnBle, "蓝牙 BLE（主用）", "ble".equals(tr) ? Color.rgb(31, 111, 235) : Color.rgb(150, 158, 170));
        recolorButton(btnWifi, "WiFi（备用）", "wifi".equals(tr) ? Color.rgb(31, 111, 235) : Color.rgb(150, 158, 170));
        sendServiceAction(BridgeService.ACTION_SET_TRANSPORT, tr, false);
    }

    private void setMode(String m) {
        mode = m;
        sp.edit().putString("mode", m).apply();
        refreshModeButtons();
    }

    private void refreshModeButtons() {
        recolorButton(btnBike, "骑行/电动车", "bike".equals(mode) ? Color.rgb(26, 127, 75) : Color.rgb(90, 100, 115));
        recolorButton(btnCar, "驾车", "car".equals(mode) ? Color.rgb(26, 127, 75) : Color.rgb(90, 100, 115));
        recolorButton(btnWalk, "步行", "walk".equals(mode) ? Color.rgb(26, 127, 75) : Color.rgb(90, 100, 115));
    }

    private int dp(int v) {
        return (int) (v * getResources().getDisplayMetrics().density + 0.5f);
    }

    private boolean pendingBleScan = false;

    private boolean blePermsGranted() {
        if (Build.VERSION.SDK_INT >= 31) {
            return checkSelfPermission(Manifest.permission.BLUETOOTH_SCAN) == PackageManager.PERMISSION_GRANTED
                    && checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED;
        }
        return checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED;
    }

    private void startBleFlow() {
        Toast.makeText(this, "正在准备蓝牙连接…", Toast.LENGTH_SHORT).show();
        if (!blePermsGranted()) {
            pendingBleScan = true;
            NavStore.bleStatus = "等待蓝牙权限授予（请在弹窗点「允许」）…";
            refreshStatus();
            if (Build.VERSION.SDK_INT >= 31) {
                requestPermissions(new String[]{Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT}, 42);
            } else {
                requestPermissions(new String[]{Manifest.permission.ACCESS_FINE_LOCATION}, 42);
            }
            return;
        }
        if (Build.VERSION.SDK_INT >= 33 && checkSelfPermission(Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED) {
            try { requestPermissions(new String[]{Manifest.permission.POST_NOTIFICATIONS}, 43); } catch (Throwable ignored) {}
        }
        startBleScanNow();
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode != 42) return;
        boolean ok = blePermsGranted();
        if (pendingBleScan) {
            pendingBleScan = false;
            if (ok) {
                startBleScanNow();
            } else {
                NavStore.bleStatus = "蓝牙权限被拒绝：请到 系统设置 → 应用 → 副屏导航 → 权限 中开启「附近的设备/蓝牙」后重试";
                refreshStatus();
                Toast.makeText(this, "蓝牙权限未允许，无法扫描", Toast.LENGTH_LONG).show();
            }
        }
    }

    private void startBleScanNow() {
        if (!ensureBluetoothOn()) return;
        setTransport("ble");
        NavStore.bleStatus = "正在启动扫描 Nav35B（若搜不到请确认副屏已通电）…";
        refreshStatus();
        sendServiceAction(BridgeService.ACTION_SCAN_BT, "ble", true);
        try {
            if (BridgeService.activeInstance != null) BridgeService.activeInstance.kickBleScan();
        } catch (Throwable t) {
            Toast.makeText(this, "启动扫描异常: " + t.getMessage(), Toast.LENGTH_LONG).show();
            return;
        }
        Toast.makeText(this, "已开始扫描副屏蓝牙 Nav35B，看下方【蓝牙状态】", Toast.LENGTH_SHORT).show();
    }

    private void requestPermissionsIfNeeded() {
        if (Build.VERSION.SDK_INT >= 23) {
            java.util.List<String> need = new java.util.ArrayList<>();
            if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
                need.add(Manifest.permission.ACCESS_FINE_LOCATION);
                need.add(Manifest.permission.ACCESS_COARSE_LOCATION);
            }
            if (Build.VERSION.SDK_INT >= 31) {
                if (checkSelfPermission(Manifest.permission.BLUETOOTH_SCAN) != PackageManager.PERMISSION_GRANTED) need.add(Manifest.permission.BLUETOOTH_SCAN);
                if (checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED) need.add(Manifest.permission.BLUETOOTH_CONNECT);
            }
            if (Build.VERSION.SDK_INT >= 33 && checkSelfPermission(Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED) {
                need.add(Manifest.permission.POST_NOTIFICATIONS);
            }
            if (need.size() > 0) requestPermissions(need.toArray(new String[0]), 42);
        }
    }

    private boolean ensureBluetoothOn() {
        try {
            BluetoothAdapter a = BluetoothAdapter.getDefaultAdapter();
            if (a == null) { Toast.makeText(this, "这台手机不支持蓝牙", Toast.LENGTH_LONG).show(); return false; }
            if (!a.isEnabled()) {
                startActivity(new Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE));
                Toast.makeText(this, "请允许开启蓝牙后，再点一次「扫描并连接副屏蓝牙」", Toast.LENGTH_LONG).show();
                return false;
            }
            return true;
        } catch (Throwable t) {
            Toast.makeText(this, "无法打开蓝牙: " + t.getMessage(), Toast.LENGTH_LONG).show();
            return false;
        }
    }

    private void openPermAndBattery() {
        requestPermissionsIfNeeded();
        try {
            startActivity(new Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS,
                    Uri.parse("package:" + getPackageName())));
        } catch (Exception ignored) {}
        try {
            Intent bi = new Intent(Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS, Uri.parse("package:" + getPackageName()));
            startActivity(bi);
        } catch (Exception ignored) {}
    }

    private void sendServiceAction(String action, String transport, boolean foreground) {
        Intent i = new Intent(this, BridgeService.class);
        i.setAction(action);
        i.putExtra(BridgeService.EXTRA_IP, ipInput.getText().toString().trim());
        if (transport != null) i.putExtra(BridgeService.EXTRA_TRANSPORT, transport);
        try {
            if (foreground && Build.VERSION.SDK_INT >= 26) startForegroundService(i); else startService(i);
        } catch (Throwable t) {
            try { startService(i); } catch (Throwable ignored) {}
        }
    }

    private void pingBoardStatus() {
        final String raw = ipInput.getText().toString().trim();
        sp.edit().putString("board_ip", raw).apply();
        NavStore.lastBoardPing = "测试中…";
        new Thread(new Runnable() {
            @Override public void run() {
                String h = raw.replace("http://", "").replace("https://", "");
                int slash = h.indexOf('/');
                if (slash >= 0) h = h.substring(0, slash);
                String base = h.contains(":") ? h : (h + ":8080");
                long t0 = System.currentTimeMillis();
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL("http://" + base + "/status").openConnection(Proxy.NO_PROXY);
                    c.setConnectTimeout(3500);
                    c.setReadTimeout(3500);
                    int code = c.getResponseCode();
                    java.io.InputStream in = c.getInputStream();
                    byte[] buf = new byte[2048];
                    int r = in.read(buf);
                    in.close();
                    String txt = r > 0 ? new String(buf, 0, r, java.nio.charset.StandardCharsets.UTF_8) : "";
                    long ms = System.currentTimeMillis() - t0;
                    NavStore.lastBoardPing = code == 200 ? ("副屏在线（HTTP 200，" + ms + "ms）") : ("异常 HTTP " + code);
                    NavStore.lastBoardStatusJson = txt;
                } catch (Exception e) {
                    NavStore.lastBoardPing = "WiFi 连接失败: " + e.getMessage();
                } finally {
                    if (c != null) c.disconnect();
                }
            }
        }).start();
    }

    private void searchPoiAsync() {
        final String key = keyInput.getText().toString().trim();
        final String kw = destInput.getText().toString().trim();
        if (key.length() == 0) { toast("请先填入并保存高德 Web 服务 Key"); return; }
        if (kw.length() == 0) { toast("请先输入目的地名称"); return; }
        sp.edit().putString("amap_key", key).apply();
        NavStore.lastAmapMsg = "正在搜索「" + kw + "」…";
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    final List<AmapNav.Poi> list = AmapNav.searchPoi(key, kw);
                    runOnUiThread(new Runnable() {
                        @Override public void run() {
                            poisBox.removeAllViews();
                            selectedPoi = null;
                            selectedPoiText.setText("");
                            if (list.isEmpty()) {
                                NavStore.lastAmapMsg = "没有搜到「" + kw + "」相关地点";
                                toast("没搜到相关地点，换个关键词试试");
                                return;
                            }
                            NavStore.lastAmapMsg = "搜到 " + list.size() + " 个候选地点，点选其中一个（或直接点下方开始自动取第1个）";
                            for (int i = 0; i < list.size() && i < 6; i++) {
                                final AmapNav.Poi p = list.get(i);
                                Button b = mkBtn(p.name + "（" + shortAddr(p.addr) + "）", Color.rgb(236, 242, 252), 13);
                                b.setTextColor(Color.rgb(25, 50, 90));
                                LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
                                lp.topMargin = dp(6);
                                b.setLayoutParams(lp);
                                b.setOnClickListener(new View.OnClickListener() {
                                    @Override public void onClick(View v) {
                                        selectedPoi = p;
                                        selectedPoiText.setText("已选目的地：" + p.name + "（" + p.addr + "）");
                                        poisBox.removeAllViews();
                                    }
                                });
                                poisBox.addView(b);
                            }
                        }
                    });
                } catch (final Exception e) {
                    runOnUiThread(new Runnable() {
                        @Override public void run() {
                            NavStore.lastAmapMsg = e.getMessage();
                            toast(e.getMessage());
                        }
                    });
                }
            }
        }).start();
    }

    private static String shortAddr(String s) {
        if (s == null || s.length() == 0) return "";
        return s.length() > 14 ? s.substring(0, 14) + "…" : s;
    }

    private void startNavAsync() {
        if (busy) return;
        final String key = keyInput.getText().toString().trim();
        final String destText = destInput.getText().toString().trim();
        if (key.length() == 0) { toast("请先填写高德「Web服务」Key"); return; }
        if (selectedPoi == null && destText.length() == 0) { toast("请先输入目的地"); return; }

        sp.edit().putString("amap_key", key).apply();
        requestPermissionsIfNeeded();

        if ("ble".equals(NavStore.transport)) {
            if (!ensureBluetoothOn()) return;
        }
        busy = true;
        NavStore.lastAmapMsg = "正在准备定位并规划路线…";

        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    // 1) 确定终点（GCJ-02）
                    final double dLonGcj, dLatGcj;
                    final String dName;
                    if (selectedPoi != null && destText.equals(selectedPoi.name)) {
                        dLonGcj = selectedPoi.lonGcj; dLatGcj = selectedPoi.latGcj; dName = selectedPoi.name;
                    } else {
                        // 尝试解析经纬度 "lon,lat"
                        double[] manual = parseLonLat(destText);
                        if (manual != null) {
                            dLonGcj = manual[0]; dLatGcj = manual[1]; dName = destText;
                        } else {
                            List<AmapNav.Poi> found = AmapNav.searchPoi(key, destText);
                            if (found.isEmpty()) throw new Exception("没搜到目的地「" + destText + "」");
                            AmapNav.Poi p = found.get(0);
                            dLonGcj = p.lonGcj; dLatGcj = p.latGcj; dName = p.name;
                        }
                    }

                    // 2) 获取起点手机定位（WGS84）
                    double[] origin = getOriginLocation(10);
                    if (origin == null) {
                        throw new Exception("10秒内没拿到手机 GPS 定位：请到室外/窗边，并确认系统定位开关已打开");
                    }

                    NavStore.lastAmapMsg = "起点 " + String.format("%.4f, %.4f", origin[0], origin[1]) + " → 终点「" + dName + "」，请求高德路线中…";
                    AmapNav.RoutePlan rp = AmapNav.planRoute(key, mode, origin[0], origin[1], dLonGcj, dLatGcj, dName);
                    BridgeService.currentTracker = new AmapNav.Tracker(rp);
                    NavStore.lastAmapMsg = "算路成功：到「" + rp.name + "」全程 " + String.format(java.util.Locale.US, "%.1f", rp.totalM / 1000.0)
                            + "km（约 " + Math.max(1, rp.totalDurS / 60) + " 分钟，" + rp.steps.size() + " 个导航路段）";
                    sendServiceAction(BridgeService.ACTION_BEGIN_SESSION, NavStore.transport, true);
                    runOnUiThread(new Runnable() {
                        @Override public void run() {
                            toast("路线已下发副屏！可以锁屏把 App 切到后台使用");
                        }
                    });
                } catch (final Exception e) {
                    NavStore.lastAmapMsg = e.getMessage();
                    runOnUiThread(new Runnable() {
                        @Override public void run() { toast(e.getMessage()); }
                    });
                } finally {
                    busy = false;
                }
            }
        }).start();
    }

    private static double[] parseLonLat(String s) {
        try {
            String[] p = s.replace('，', ',').split(",");
            if (p.length != 2) return null;
            double lon = Double.parseDouble(p[0].trim()), lat = Double.parseDouble(p[1].trim());
            if (lon < 70 || lon > 140 || lat < 15 || lat > 55) return null;
            return new double[]{lon, lat};
        } catch (Exception e) { return null; }
    }

    /** 返回 [latWgs, lonWgs] */
    private double[] getOriginLocation(int timeoutSec) {
        try {
            final LocationManager lm = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
            if (lm == null || checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) return null;

            Location best = null;
            String[] provs = {LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER};
            long now = System.currentTimeMillis();
            for (String pr : provs) {
                try {
                    Location l = lm.getLastKnownLocation(pr);
                    if (l != null && now - l.getTime() < 3 * 60 * 1000L) {
                        if (best == null || l.getTime() > best.getTime()) best = l;
                    }
                } catch (Exception ignored) {}
            }
            if (best != null) return new double[]{best.getLatitude(), best.getLongitude()};

            final Location[] result = new Location[1];
            final CountDownLatch latch = new CountDownLatch(1);
            LocationListener oneShot = new LocationListener() {
                @Override public void onLocationChanged(Location loc) {
                    if (loc == null) return;
                    synchronized (result) {
                        if (result[0] == null) { result[0] = loc; latch.countDown(); }
                    }
                }
                @Override public void onStatusChanged(String provider, int status, android.os.Bundle extras) {}
                @Override public void onProviderEnabled(String provider) {}
                @Override public void onProviderDisabled(String provider) {}
            };
            try { lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 500L, 0f, oneShot); } catch (Exception ignored) {}
            try { lm.requestLocationUpdates(LocationManager.NETWORK_PROVIDER, 1000L, 0f, oneShot); } catch (Exception ignored) {}
            latch.await(timeoutSec, TimeUnit.SECONDS);
            lm.removeUpdates(oneShot);
            synchronized (result) {
                return result[0] != null ? new double[]{result[0].getLatitude(), result[0].getLongitude()} : null;
            }
        } catch (Throwable t) {
            return null;
        }
    }

    private void toast(String s) {
        String t = s == null ? "未知提示" : (s.length() > 120 ? s.substring(0, 120) : s);
        Toast.makeText(this, t, Toast.LENGTH_LONG).show();
    }

    private static String localPhoneIp() {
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
                        if (ni.getName() != null && ni.getName().startsWith("wlan")) return ip;
                        if (fallback.length() == 0) fallback = ip;
                    }
                }
            }
            return fallback;
        } catch (Throwable t) { return ""; }
    }

    private static String subnet3(String ip) {
        if (ip == null) return "";
        String[] p = ip.trim().split("\\.");
        return p.length >= 3 ? p[0] + "." + p[1] + "." + p[2] : "";
    }

    private void refreshStatus() {
        StringBuilder sb = new StringBuilder();
        String tr = NavStore.transport;
        sb.append("【推送通道】").append("ble".equals(tr) ? "蓝牙 BLE 直推" : "WiFi 网络备用").append("（v").append(NavStore.APP_VER).append("）\n");
        sb.append("【蓝牙状态】").append(NavStore.bleStatus);
        if (NavStore.bleConnected && System.currentTimeMillis() - NavStore.bleLastHbTs > 5000 && NavStore.bleLastHbTs > 0) {
            sb.append("（注意：5秒未收到副屏心跳）");
        }
        sb.append('\n');
        if ("wifi".equals(tr)) {
            String pip = localPhoneIp();
            String raw = ipInput.getText().toString().trim().replace("http://", "").replace("https://", "");
            String pSub = subnet3(pip), bSub = subnet3(raw);
            sb.append("【WiFi 状态】").append(NavStore.lastBoardPing).append('\n');
            if (pip.length() > 0 && bSub.length() > 0 && !pSub.equals(bSub)) {
                sb.append("⚠ 网段不一致：手机 ").append(pip).append("，副屏在 ").append(raw).append("（请连同一 WiFi）\n");
            }
            if (NavStore.lastBoardStatusJson.length() > 0) sb.append("副屏状态回报：").append(NavStore.lastBoardStatusJson).append('\n');
        }
        sb.append('\n');
        sb.append("【推送统计】成功 ").append(NavStore.pushOk).append(" / 失败 ").append(NavStore.pushFail).append('\n');
        sb.append(NavStore.lastPushMsg).append("\n\n");
        sb.append("【路线与推进】\n").append(NavStore.navSummary).append("\n\n");
        sb.append("【高德接口】\n").append(NavStore.lastAmapMsg).append("\n\n");
        sb.append("【手机 GPS】\n").append(NavStore.gpsText);
        statusText.setText(sb.toString());
    }

    @Override
    protected void onResume() {
        super.onResume();
        uiHandler.removeCallbacks(ticker);
        uiHandler.post(ticker);
    }

    @Override
    protected void onPause() {
        uiHandler.removeCallbacks(ticker);
        super.onPause();
    }
}
