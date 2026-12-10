package io.github.picoconnectandroid.net

import android.content.Context
import android.net.nsd.NsdManager
import android.net.nsd.NsdServiceInfo
import android.net.wifi.WifiManager
import android.util.Log
import pico.proto.service.BroadcastMessage
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.Inet4Address
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.NetworkInterface
import java.util.concurrent.ConcurrentLinkedQueue
import java.util.concurrent.atomic.AtomicBoolean

/**
 * LAN discovery compatible with PICO Connect:
 * - UDP broadcast of `ps_service.BroadcastMessage` on ports 61375 / 61537 / 61735 every 2 s
 * - mDNS / DNS-SD service `_picoxrss2._tcp`
 * Headsets found either way are reported through [onPeer] (service id + TCP address).
 */
class Discovery(
    private val context: Context,
    private val serviceId: String,
    private val tcpPort: Int,
    private val onPeer: (serviceId: String, addr: InetSocketAddress, method: String) -> Unit,
    private val log: (String) -> Unit,
) {
    private val running = AtomicBoolean(false)
    private val sockets = mutableListOf<DatagramSocket>()
    private var multicastLock: WifiManager.MulticastLock? = null
    private var nsd: NsdManager? = null
    private var regListener: NsdManager.RegistrationListener? = null
    private var discListener: NsdManager.DiscoveryListener? = null
    private val resolveQueue = ConcurrentLinkedQueue<NsdServiceInfo>()
    private val resolving = AtomicBoolean(false)

    fun start() {
        if (!running.compareAndSet(false, true)) return
        val wifi = context.applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
        multicastLock = wifi.createMulticastLock("pico-connect-discovery").apply {
            setReferenceCounted(false); acquire()
        }
        val announce = BroadcastMessage.newBuilder()
            .setPassword(BROADCAST_PASSWORD).setId(serviceId).setPort(tcpPort).build().toByteArray()
        for (port in BROADCAST_PORTS) {
            try {
                val s = DatagramSocket(null).apply {
                    reuseAddress = true
                    broadcast = true
                    bind(InetSocketAddress(port))
                }
                synchronized(sockets) { sockets += s }
                Thread({ recvLoop(s, port) }, "pico-disc-rx-$port").apply { isDaemon = true }.start()
                Thread({ announceLoop(s, port, announce) }, "pico-disc-tx-$port").apply { isDaemon = true }.start()
            } catch (e: Exception) {
                log("UDP discovery port $port unavailable: ${e.message}")
            }
        }
        startMdns()
    }

    fun stop() {
        if (!running.compareAndSet(true, false)) return
        synchronized(sockets) { sockets.forEach { it.close() }; sockets.clear() }
        nsd?.let { m ->
            regListener?.let { runCatching { m.unregisterService(it) } }
            discListener?.let { runCatching { m.stopServiceDiscovery(it) } }
        }
        regListener = null; discListener = null
        multicastLock?.let { runCatching { it.release() } }
        multicastLock = null
    }

    private fun announceLoop(s: DatagramSocket, port: Int, announce: ByteArray) {
        while (running.get() && !s.isClosed) {
            for (dst in broadcastAddresses()) {
                try { s.send(DatagramPacket(announce, announce.size, dst, port)) } catch (_: Exception) {}
            }
            try { Thread.sleep(2000) } catch (_: InterruptedException) { break }
        }
    }

    private fun recvLoop(s: DatagramSocket, port: Int) {
        val buf = ByteArray(4096)
        while (running.get() && !s.isClosed) {
            try {
                val p = DatagramPacket(buf, buf.size)
                s.receive(p)
                val msg = BroadcastMessage.parseFrom(p.data.copyOfRange(p.offset, p.offset + p.length))
                if (msg.password == BROADCAST_PASSWORD && msg.id != serviceId &&
                    !msg.id.startsWith("xre_") && msg.port in 1..65535
                ) {
                    onPeer(msg.id, InetSocketAddress(p.address, msg.port), "udp:$port")
                }
            } catch (e: Exception) {
                if (!running.get()) break
            }
        }
    }

    private fun broadcastAddresses(): List<InetAddress> {
        val out = mutableListOf<InetAddress>()
        try {
            for (ni in NetworkInterface.getNetworkInterfaces()) {
                if (!ni.isUp || ni.isLoopback) continue
                for (ia in ni.interfaceAddresses) {
                    val b = ia.broadcast ?: continue
                    if (ia.address is Inet4Address && b !in out) out += b
                }
            }
        } catch (_: Exception) {}
        val global = InetAddress.getByName("255.255.255.255")
        if (global !in out) out += global
        return out
    }

    private fun startMdns() {
        val m = context.getSystemService(Context.NSD_SERVICE) as NsdManager
        nsd = m
        val info = NsdServiceInfo().apply {
            serviceName = serviceId
            serviceType = MDNS_TYPE
            port = tcpPort
        }
        regListener = object : NsdManager.RegistrationListener {
            override fun onServiceRegistered(i: NsdServiceInfo) { log("mDNS registered ${i.serviceName}") }
            override fun onRegistrationFailed(i: NsdServiceInfo, code: Int) { log("mDNS register failed: $code") }
            override fun onServiceUnregistered(i: NsdServiceInfo) {}
            override fun onUnregistrationFailed(i: NsdServiceInfo, code: Int) {}
        }
        runCatching { m.registerService(info, NsdManager.PROTOCOL_DNS_SD, regListener) }
            .onFailure { log("mDNS register error: ${it.message}") }
        discListener = object : NsdManager.DiscoveryListener {
            override fun onDiscoveryStarted(t: String) {}
            override fun onDiscoveryStopped(t: String) {}
            override fun onStartDiscoveryFailed(t: String, code: Int) { log("mDNS browse failed: $code") }
            override fun onStopDiscoveryFailed(t: String, code: Int) {}
            override fun onServiceLost(i: NsdServiceInfo) {}
            override fun onServiceFound(i: NsdServiceInfo) {
                if (i.serviceName == serviceId || i.serviceName.startsWith("xre_")) return
                resolveQueue.add(i)
                resolveNext()
            }
        }
        runCatching { m.discoverServices(MDNS_TYPE, NsdManager.PROTOCOL_DNS_SD, discListener) }
            .onFailure { log("mDNS browse error: ${it.message}") }
    }

    @Suppress("DEPRECATION")
    private fun resolveNext() {
        val m = nsd ?: return
        if (!running.get() || !resolving.compareAndSet(false, true)) return
        val next = resolveQueue.poll()
        if (next == null) { resolving.set(false); return }
        m.resolveService(next, object : NsdManager.ResolveListener {
            override fun onResolveFailed(i: NsdServiceInfo, code: Int) {
                resolving.set(false); resolveNext()
            }
            override fun onServiceResolved(i: NsdServiceInfo) {
                val host = i.host
                if (host is Inet4Address && i.port > 0) {
                    onPeer(i.serviceName, InetSocketAddress(host, i.port), "mdns")
                }
                resolving.set(false); resolveNext()
            }
        })
    }

    companion object {
        private const val TAG = "Discovery"
        const val BROADCAST_PASSWORD = "PicoStreamingServiceDiscoveryBroadcast000"
        val BROADCAST_PORTS = intArrayOf(61375, 61537, 61735)
        const val MDNS_TYPE = "_picoxrss2._tcp"
    }
}
