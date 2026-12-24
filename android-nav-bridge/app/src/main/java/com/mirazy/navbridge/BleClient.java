package com.mirazy.navbridge;

import android.annotation.SuppressLint;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothGatt;
import android.bluetooth.BluetoothGattCallback;
import android.bluetooth.BluetoothGattCharacteristic;
import android.bluetooth.BluetoothGattDescriptor;
import android.bluetooth.BluetoothGattService;
import android.bluetooth.BluetoothManager;
import android.bluetooth.BluetoothProfile;
import android.bluetooth.le.BluetoothLeScanner;
import android.bluetooth.le.ScanCallback;
import android.bluetooth.le.ScanFilter;
import android.bluetooth.le.ScanResult;
import android.bluetooth.le.ScanSettings;
import android.content.Context;
import android.os.Build;
import android.os.ParcelUuid;
import android.os.SystemClock;

import java.util.ArrayList;
import java.util.ArrayDeque;
import java.util.List;
import java.util.UUID;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/** 手机作 BLE Central，连接副屏 GATT 外设 Nav35B，串行分片下发二进制帧，带自动重连与写超时自愈 */
@SuppressLint("MissingPermission")
public class BleClient {
    private final Context ctx;
    private final BluetoothManager btMgr;
    private final BluetoothAdapter adapter;

    private final ScheduledExecutorService ioExec = Executors.newSingleThreadScheduledExecutor();
    private final ArrayDeque<byte[]> writeQueue = new ArrayDeque<>();
    private BluetoothGatt gatt;
    private BluetoothDevice targetDevice;
    private BluetoothGattCharacteristic rxChar;
    private BluetoothGattCharacteristic txChar;

    private volatile boolean autoConnect = true;
    private volatile boolean closed = false;
    private volatile boolean servicesReady = false;
    private volatile boolean writeInFlight = false;
    private volatile long writeStartMs = 0L;
    private volatile int mtu = 23;
    private int txSeq = 1;
    private long sessionId = (long) (System.currentTimeMillis() & 0xffff);

    // 接收副屏 Notify 的重组状态
    private byte[] rxBuf = new byte[1024];
    private boolean rxActive = false;
    private int rxType = 0, rxLen = 0, rxUsed = 0, rxSeq = -1;
    private long rxLastTs = 0L;

    public BleClient(Context ctx) {
        this.ctx = ctx.getApplicationContext();
        this.btMgr = (BluetoothManager) this.ctx.getSystemService(Context.BLUETOOTH_SERVICE);
        this.adapter = btMgr != null ? btMgr.getAdapter() : null;
        startWatchdog();
    }

    private boolean hasBlePerm() {
        if (Build.VERSION.SDK_INT >= 31) {
            return ctx.checkSelfPermission(android.Manifest.permission.BLUETOOTH_CONNECT) == android.content.pm.PackageManager.PERMISSION_GRANTED
                    && ctx.checkSelfPermission(android.Manifest.permission.BLUETOOTH_SCAN) == android.content.pm.PackageManager.PERMISSION_GRANTED;
        }
        return true;
    }

    public boolean isReady() {
        return servicesReady && gatt != null && rxChar != null;
    }

    private int scanRound = 0;
    private long lastConnectStart = 0L;

    public void startAutoConnect() {
        autoConnect = true;
        ioExec.execute(new Runnable() {
            @Override public void run() { startScanInternal(); }
        });
    }

    public void forceRescan() {
        autoConnect = true;
        ioExec.execute(new Runnable() {
            @Override public void run() {
                scanRound++;
                if (!isReady()) {
                    closeGatt();
                    targetDevice = null;
                } else {
                    NavStore.bleStatus = "副屏蓝牙已连接，无需重连";
                    return;
                }
                startScanInternal();
            }
        });
    }

    public void stopAutoConnect() {
        autoConnect = false;
        ioExec.execute(new Runnable() {
            @Override public void run() { stopScanInternal(); }
        });
    }

    public void disconnectNow() {
        autoConnect = false;
        ioExec.execute(new Runnable() {
            @Override public void run() {
                stopScanInternal();
                closeGatt();
                NavStore.bleConnected = false;
                NavStore.bleStatus = "已手动断开蓝牙";
            }
        });
    }

    public void shutdown() {
        closed = true;
        autoConnect = false;
        try {
            ioExec.shutdownNow();
        } catch (Exception ignored) {}
        closeGattQuietly();
    }

    private void closeGattQuietly() {
        try { if (gatt != null) gatt.close(); } catch (Throwable ignored) {}
        gatt = null;
    }

    private void startScanInternal() {
        if (closed || !autoConnect || isReady()) return;
        if (gatt != null && targetDevice != null) {
            // 已有目标设备直接重连，比反复扫更快
            connectTo(targetDevice);
            return;
        }
        if (adapter == null || !adapter.isEnabled()) {
            NavStore.bleStatus = "手机蓝牙未开启（请下拉打开蓝牙）";
            scheduleRescan(4000);
            return;
        }
        if (!hasBlePerm()) {
            NavStore.bleStatus = "缺少蓝牙权限（请在系统权限设置中允许蓝牙/附近设备）";
            return;
        }
        try {
            BluetoothLeScanner scanner = adapter.getBluetoothLeScanner();
            if (scanner == null) { scheduleRescan(3000); return; }
            NavStore.bleScanning = true;
            NavStore.bleStatus = "正在搜索副屏蓝牙 " + BleProtocol.DEV_NAME + " …（请确认副屏已通电亮屏）";
            List<ScanFilter> filters = new ArrayList<>();
            filters.add(new ScanFilter.Builder().setServiceUuid(ParcelUuid.fromString(BleProtocol.SERVICE_UUID_STR)).build());
            filters.add(new ScanFilter.Builder().setDeviceName(BleProtocol.DEV_NAME).build());
            ScanSettings st = new ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build();
            scanner.startScan(filters, st, scanCb);
            final int myRound = ++scanRound;
            ioExec.schedule(new Runnable() {
                @Override public void run() {
                    if (myRound != scanRound || closed || !autoConnect || isReady()) return;
                    stopScanInternal();
                    NavStore.bleStatus = "12秒未搜到 " + BleProtocol.DEV_NAME + "，3秒后自动重扫（确认副屏已开机且未被别的手机占用蓝牙）";
                    scheduleRescan(3000);
                }
            }, 12, TimeUnit.SECONDS);
        } catch (Throwable t) {
            NavStore.bleStatus = "扫描异常: " + t.getMessage();
            scheduleRescan(4000);
        }
    }

    private void stopScanInternal() {
        try {
            if (adapter != null && adapter.getBluetoothLeScanner() != null) {
                adapter.getBluetoothLeScanner().stopScan(scanCb);
            }
        } catch (Throwable ignored) {}
        NavStore.bleScanning = false;
    }

    private void scheduleRescan(long delayMs) {
        if (!autoConnect || closed) return;
        ioExec.schedule(new Runnable() {
            @Override public void run() { startScanInternal(); }
        }, delayMs, TimeUnit.MILLISECONDS);
    }

    private final ScanCallback scanCb = new ScanCallback() {
        @Override public void onScanResult(int callbackType, ScanResult result) {
            BluetoothDevice dev = result.getDevice();
            if (dev == null) return;
            boolean match = false;
            try {
                List<android.os.ParcelUuid> uuids = result.getScanRecord() != null
                        ? result.getScanRecord().getServiceUuids() : null;
                if (uuids != null) {
                    for (ParcelUuid u : uuids) {
                        if (u.getUuid().toString().equalsIgnoreCase(BleProtocol.SERVICE_UUID_STR)) match = true;
                    }
                }
                if (BleProtocol.DEV_NAME.equals(dev.getName())) match = true;
            } catch (Throwable ignored) {}
            if (!match) return;

            stopScanInternal();
            synchronized (BleClient.this) {
                if (isReady() || writeInFlight) return;
            }
            NavStore.bleDeviceMac = dev.getAddress();
            NavStore.bleStatus = "找到副屏 " + dev.getAddress() + "，连接中…";
            ioExec.execute(new Runnable() {
                @Override public void run() { connectTo(dev); }
            });
        }

        @Override public void onScanFailed(int errorCode) {
            NavStore.bleScanning = false;
            NavStore.bleStatus = "蓝牙扫描失败 code=" + errorCode + "，3秒后重试";
            scheduleRescan(3000);
        }
    };

    private synchronized void connectTo(BluetoothDevice dev) {
        if (closed || !autoConnect) return;
        try {
            if (gatt != null) { gatt.close(); gatt = null; }
            targetDevice = dev;
            servicesReady = false;
            writeQueue.clear();
            writeInFlight = false;
            mtu = 23;
            NavStore.bleMtu = 23;
            lastConnectStart = System.currentTimeMillis();
            if (Build.VERSION.SDK_INT >= 26) {
                gatt = dev.connectGatt(ctx, false, gattCb, BluetoothDevice.TRANSPORT_LE);
            } else {
                gatt = dev.connectGatt(ctx, false, gattCb);
            }
            final BluetoothGatt gRef = gatt;
            ioExec.schedule(new Runnable() {
                @Override public void run() {
                    if (closed || !autoConnect || servicesReady || gatt != gRef) return;
                    if (System.currentTimeMillis() - lastConnectStart >= 19000) {
                        NavStore.bleStatus = "连接超时未就绪，重新搜索副屏…";
                        closeGatt();
                        targetDevice = null;
                        scheduleRescan(1500);
                    }
                }
            }, 20, TimeUnit.SECONDS);
        } catch (Throwable t) {
            NavStore.bleStatus = "连接发起失败: " + t.getMessage();
            scheduleRescan(4000);
        }
    }

    private synchronized void closeGatt() {
        servicesReady = false;
        writeInFlight = false;
        writeQueue.clear();
        rxChar = null;
        txChar = null;
        try { if (gatt != null) gatt.close(); } catch (Throwable ignored) {}
        gatt = null;
    }

    private final BluetoothGattCallback gattCb = new BluetoothGattCallback() {
        @Override public void onConnectionStateChange(BluetoothGatt g, int status, int newState) {
            ioExec.execute(new Runnable() {
                @Override public void run() {
                    if (closed) return;
                    if (newState == BluetoothProfile.STATE_CONNECTED) {
                        NavStore.bleConnected = true;
                        NavStore.bleStatus = "GATT 已连接，发现服务与协商 MTU…";
                        try { g.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH); } catch (Throwable ignored) {}
                        try { g.requestMtu(247); } catch (Throwable ignored) {}
                        ioExec.schedule(new Runnable() {
                            @Override public void run() {
                                if (!servicesReady && gatt == g) {
                                    try { g.discoverServices(); } catch (Throwable ignored) {}
                                }
                            }
                        }, 1200, TimeUnit.MILLISECONDS);
                    } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                        boolean wasReady = servicesReady;
                        closeGatt();
                        NavStore.bleConnected = false;
                        NavStore.bleStatus = wasReady ? "蓝牙断开，2.5秒后自动重连…" : ("连接失败 status=" + status + "，3秒后重试");
                        if (autoConnect) scheduleRescan(status == 0 ? 2500 : 3000);
                    }
                }
            });
        }

        @Override public void onMtuChanged(BluetoothGatt g, int newMtu, int status) {
            ioExec.execute(new Runnable() {
                @Override public void run() {
                    if (status == BluetoothGatt.GATT_SUCCESS) {
                        mtu = newMtu;
                        NavStore.bleMtu = newMtu;
                    }
                    try { g.discoverServices(); } catch (Throwable ignored) {}
                }
            });
        }

        @Override public void onServicesDiscovered(BluetoothGatt g, int status) {
            ioExec.execute(new Runnable() {
                @Override public void run() {
                    if (closed || gatt != g) return;
                    BluetoothGattService svc = null;
                    try { svc = g.getService(UUID.fromString(BleProtocol.SERVICE_UUID_STR)); } catch (Throwable ignored) {}
                    if (svc == null) {
                        NavStore.bleStatus = "未找到导航 GATT 服务（副屏固件版本是否已更新？）";
                        try { g.disconnect(); } catch (Throwable ignored) {}
                        return;
                    }
                    rxChar = svc.getCharacteristic(UUID.fromString(BleProtocol.RX_UUID_STR));
                    txChar = svc.getCharacteristic(UUID.fromString(BleProtocol.TX_UUID_STR));
                    if (rxChar == null || txChar == null) {
                        NavStore.bleStatus = "GATT 特征值缺失（固件服务不完整）";
                        try { g.disconnect(); } catch (Throwable ignored) {}
                        return;
                    }
                    try {
                        g.setCharacteristicNotification(txChar, true);
                        BluetoothGattDescriptor desc = txChar.getDescriptor(UUID.fromString(BleProtocol.CCC_UUID_STR));
                        if (desc != null) {
                            writeCcc(g, desc);
                            return;
                        }
                    } catch (Throwable t) {
                        NavStore.bleStatus = "订阅通知失败: " + t.getMessage();
                        return;
                    }
                    markReady();
                }
            });
        }

        @Override public void onDescriptorWrite(BluetoothGatt g, BluetoothGattDescriptor descriptor, int status) {
            ioExec.execute(new Runnable() {
                @Override public void run() { markReady(); }
            });
        }

        @Override public void onCharacteristicWrite(BluetoothGatt g, BluetoothGattCharacteristic characteristic, int status) {
            ioExec.execute(new Runnable() {
                @Override public void run() {
                    writeInFlight = false;
                    pumpWrites();
                }
            });
        }

        @Override public void onCharacteristicChanged(BluetoothGatt g, BluetoothGattCharacteristic characteristic) {
            byte[] val = characteristic.getValue();
            if (val != null) handleRx(val);
        }

        @Override public void onCharacteristicChanged(BluetoothGatt g, BluetoothGattCharacteristic characteristic, byte[] value) {
            if (value != null) handleRx(value);
        }
    };

    private void writeCcc(BluetoothGatt g, BluetoothGattDescriptor desc) {
        try {
            if (Build.VERSION.SDK_INT >= 33) {
                g.writeDescriptor(desc, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE);
            } else {
                desc.setValue(BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE);
                g.writeDescriptor(desc);
            }
        } catch (Throwable t) {
            markReady();
        }
    }

    private synchronized void markReady() {
        if (servicesReady) return;
        servicesReady = true;
        NavStore.bleConnected = true;
        NavStore.bleStatus = "副屏已连接（MTU " + mtu + "），推送就绪";
        // 发送握手
        byte[] hs = new byte[]{(byte) 1, (byte) 1, (byte) (sessionId & 0xff), (byte) ((sessionId >> 8) & 0xff)};
        enqueueFramesLocked(BleProtocol.TYPE_CONN, hs);
        pumpWrites();
    }

    public void sendSnapshot(byte[] payload) {
        if (!isReady()) return;
        ioExec.execute(new Runnable() {
            @Override public void run() {
                synchronized (BleClient.this) {
                    if (!servicesReady) return;
                    trimIfNeededLocked();
                    enqueueFramesLocked(BleProtocol.TYPE_SNAP, payload);
                    pumpWrites();
                }
            }
        });
    }

    public void sendRoute(byte[] payload) {
        if (!isReady()) return;
        ioExec.execute(new Runnable() {
            @Override public void run() {
                synchronized (BleClient.this) {
                    if (!servicesReady) return;
                    enqueueFramesLocked(BleProtocol.TYPE_ROUTE, payload);
                    pumpWrites();
                }
            }
        });
    }

    public void sendMapScene(byte[] payload) {
        if (!isReady()) return;
        ioExec.execute(new Runnable() {
            @Override public void run() {
                synchronized (BleClient.this) {
                    if (!servicesReady) return;
                    enqueueFramesLocked(BleProtocol.TYPE_MAP, payload);
                    pumpWrites();
                }
            }
        });
    }

    private void trimIfNeededLocked() {
        // 旧积压帧直接丢弃（显示投影新包天然替代旧包）
        while (writeQueue.size() > 48) writeQueue.pollFirst();
    }

    private void enqueueFramesLocked(byte type, byte[] payload) {
        int frameMax = Math.min(Math.max(mtu - 3, 20), 512);
        int chunk = frameMax - 12;
        if (chunk < 1) chunk = 8;
        int total = payload.length;
        int seq = txSeq++;
        if (txSeq <= 0 || txSeq > 65535) txSeq = 1;
        int off = 0;
        do {
            int len = Math.min(chunk, total - off);
            int flags = (off == 0 ? 1 : 0) | (off + len == total ? 2 : 0);
            byte[] f = BleProtocol.makeFrame(type, flags, seq, off, total, payload, off, len);
            writeQueue.offerLast(f);
            off += len;
        } while (off < total);
    }

    private void pumpWrites() {
        synchronized (this) {
            if (!servicesReady || gatt == null || rxChar == null || writeInFlight) return;
            byte[] next = writeQueue.pollFirst();
            if (next == null) return;
            try {
                writeInFlight = true;
                writeStartMs = SystemClock.elapsedRealtime();
                boolean ok;
                if (Build.VERSION.SDK_INT >= 33) {
                    int type = isUrgentFrame(next) ? BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
                            : BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE;
                    ok = gatt.writeCharacteristic(rxChar, next, type) == android.bluetooth.BluetoothStatusCodes.SUCCESS;
                } else {
                    int type = isUrgentFrame(next) ? BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
                            : BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE;
                    rxChar.setWriteType(type);
                    rxChar.setValue(next);
                    ok = gatt.writeCharacteristic(rxChar);
                }
                if (!ok) {
                    writeInFlight = false;
                    // 写接口返回失败：稍后重试同一队列（不丢包）
                    ioExec.schedule(new Runnable() {
                        @Override public void run() { synchronized (BleClient.this) { pumpWrites(); } }
                    }, 30, TimeUnit.MILLISECONDS);
                }
            } catch (Throwable t) {
                writeInFlight = false;
            }
        }
    }

    private boolean isUrgentFrame(byte[] frame) {
        return frame != null && frame.length >= 3 && frame[2] == BleProtocol.TYPE_CONN;
    }

    private void startWatchdog() {
        ioExec.scheduleWithFixedDelay(new Runnable() {
            @Override public void run() {
                synchronized (BleClient.this) {
                    if (closed) return;
                    long now = SystemClock.elapsedRealtime();
                    if (writeInFlight && now - writeStartMs > 350) {
                        // 某些 ROM 偶发丢写回调：自愈继续发队列，避免卡死整条链路
                        writeInFlight = false;
                    }
                    if (servicesReady && !writeInFlight && !writeQueue.isEmpty()) pumpWrites();
                }
            }
        }, 200, 150, TimeUnit.MILLISECONDS);
    }

    private void handleRx(byte[] data) {
        try {
            int len = data.length;
            if (len < 12 || (data[0] & 0xff) != 0xB7 || data[1] != 1) return;
            int crcRx = (data[len - 2] & 0xff) | ((data[len - 1] & 0xff) << 8);
            if (BleProtocol.crc16(data, 0, len - 2) != crcRx) return;

            int type = data[2] & 0xff, flags = data[3] & 0xff;
            int seq = (data[4] & 0xff) | ((data[5] & 0xff) << 8);
            int off = (data[6] & 0xff) | ((data[7] & 0xff) << 8);
            int total = (data[8] & 0xff) | ((data[9] & 0xff) << 8);
            int n = len - 12;
            long now = System.currentTimeMillis();
            if (now - rxLastTs > 1500) rxActive = false;
            rxLastTs = now;
            NavStore.bleLastRxFrameTs = now;

            if ((flags & 1) != 0) {
                if (total <= 0 || total > rxBuf.length) return;
                rxType = type; rxLen = total; rxSeq = seq; rxUsed = 0; rxActive = true;
            }
            if (!rxActive || type != rxType || seq != rxSeq || off != rxUsed || off + n > rxLen) {
                rxActive = false;
                return;
            }
            System.arraycopy(data, 10, rxBuf, off, n);
            rxUsed += n;
            if (rxUsed == rxLen) {
                rxActive = false;
                onBoardMessage(rxType, rxBuf, rxLen);
            }
        } catch (Throwable ignored) {}
    }

    private void onBoardMessage(int type, byte[] payload, int len) {
        if (type == BleProtocol.TYPE_HB || type == BleProtocol.TYPE_CONN) {
            NavStore.bleLastHbTs = System.currentTimeMillis();
            NavStore.bleConnected = true;
            NavStore.bleStatus = "副屏已连接 · MTU " + mtu + " · 心跳正常";
        }
    }
}
