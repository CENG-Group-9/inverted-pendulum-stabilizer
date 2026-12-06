package tr.edu.gtu.group9.pendulum_mobile_app

import android.content.Context
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import android.os.Bundle
import io.flutter.embedding.android.FlutterActivity

/**
 * The ESP32 access point has no internet. Android then keeps mobile data as the default network
 * and sends the app's sockets there, where 192.168.4.1 is unreachable. While a Wi-Fi network is
 * up, the app process is bound to it, with or without internet.
 */
class MainActivity : FlutterActivity() {
    private var connectivityManager: ConnectivityManager? = null
    private var wifiCallback: ConnectivityManager.NetworkCallback? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        bindToWifi()
    }

    override fun onDestroy() {
        unbindFromWifi()
        super.onDestroy()
    }

    private fun bindToWifi() {
        val manager = getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
        val request = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .build()
        val callback = object : ConnectivityManager.NetworkCallback() {
            override fun onAvailable(network: Network) {
                manager.bindProcessToNetwork(network)
            }

            override fun onLost(network: Network) {
                if (manager.boundNetworkForProcess == network) {
                    manager.bindProcessToNetwork(null)
                }
            }
        }
        manager.registerNetworkCallback(request, callback)
        connectivityManager = manager
        wifiCallback = callback
    }

    private fun unbindFromWifi() {
        val manager = connectivityManager ?: return
        wifiCallback?.let { manager.unregisterNetworkCallback(it) }
        manager.bindProcessToNetwork(null)
        wifiCallback = null
    }
}
