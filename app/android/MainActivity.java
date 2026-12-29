package com.innovatronics.chess;

import android.annotation.SuppressLint;
import android.app.Activity;
import android.graphics.Color;
import android.os.*;
import android.view.*;
import android.webkit.*;
import android.widget.Toast;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.*;
import org.json.JSONObject;

@SuppressWarnings("deprecation")
public final class MainActivity extends Activity {
    private static final String LOCAL="file:///android_asset/index.html";
    private WebView web;
    private volatile Port port;
    private volatile boolean destroyed;
    private final ExecutorService io=Executors.newSingleThreadExecutor();
    private final Handler main=new Handler(Looper.getMainLooper());

    @Override @SuppressLint("SetJavaScriptEnabled")
    public void onCreate(Bundle state) {
        super.onCreate(state);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        web=new WebView(this);web.setBackgroundColor(Color.BLACK);
        WebSettings s=web.getSettings();
        s.setJavaScriptEnabled(true);s.setDomStorageEnabled(true);
        s.setAllowFileAccess(false);s.setAllowContentAccess(false);
        s.setAllowFileAccessFromFileURLs(false);s.setAllowUniversalAccessFromFileURLs(false);
        s.setTextZoom(100);s.setSupportMultipleWindows(false);s.setSupportZoom(false);
        s.setCacheMode(WebSettings.LOAD_NO_CACHE);
        web.setWebViewClient(new WebViewClient(){
            @Override public boolean shouldOverrideUrlLoading(WebView view,String url){return true;}
            @Override public boolean shouldOverrideUrlLoading(WebView view,WebResourceRequest request){return true;}
            @Override public WebResourceResponse shouldInterceptRequest(WebView v,WebResourceRequest r){
                if(r.getUrl().toString().startsWith("file:///android_asset/")) return null;
                return new WebResourceResponse("text/plain","utf-8",new java.io.ByteArrayInputStream(new byte[0]));
            }
            @Override public void onPageFinished(WebView view,String url){
                if(LOCAL.equals(url))view.evaluateJavascript("typeof window.appBack==='function'",ok->{
                    if(!"true".equals(ok))Toast.makeText(MainActivity.this,"Update Android System WebView or Chrome and relaunch.",Toast.LENGTH_LONG).show();
                });
            }
        });
        web.addJavascriptInterface(new Tablet(),"Tablet");
        setContentView(web);immersive();web.loadUrl(LOCAL);
    }
    private void immersive(){
        getWindow().getDecorView().setSystemUiVisibility(
          View.SYSTEM_UI_FLAG_FULLSCREEN|View.SYSTEM_UI_FLAG_HIDE_NAVIGATION|
          View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY|View.SYSTEM_UI_FLAG_LAYOUT_STABLE|
          View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN|View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
    }
    @Override public void onWindowFocusChanged(boolean focus){super.onWindowFocusChanged(focus);if(focus)immersive();}
    @Override public void onBackPressed(){web.evaluateJavascript("if(window.appBack)window.appBack()",null);}
    @Override protected void onPause(){
        web.evaluateJavascript("if(window.sleepApp)window.sleepApp()",null);web.onPause();super.onPause();
    }
    @Override protected void onResume(){super.onResume();web.onResume();immersive();}
    @Override protected void onDestroy(){
        destroyed=true;drop();io.shutdownNow();
        web.removeJavascriptInterface("Tablet");web.destroy();super.onDestroy();
    }
    private void event(String kind,String data){
        if(!destroyed)web.evaluateJavascript("window.usbEvent&&window.usbEvent("+
            JSONObject.quote(kind)+","+JSONObject.quote(data)+")",null);
    }
    private void drop(){
        Port p=port;port=null;
        if(p!=null){
            p.running=false;
            new Thread(()->{try{p.socket.close();}catch(Exception ignored){}}).start();
        }
    }
    private void failed(String why){drop();event("closed",why);}
    private void request(){
        drop();
        Port next=new Port();
        port=next;
        io.execute(next);
    }
    final class Tablet {
        @JavascriptInterface public void connect(){main.post(()->{if(!destroyed)request();});}
        @JavascriptInterface public void disconnect(){main.post(()->{drop();event("closed","Disconnected");});}
        @JavascriptInterface public void leave(){main.post(()->finish());}
        @JavascriptInterface public boolean send(String text){
            Port p=port;
            if(p==null||!p.running||text==null||text.length()>1024||!text.matches("[ -~]+"))return false;
            try{
                JSONObject f=new JSONObject(text);
                if(f.getInt("v")!=2 || !f.getString("sid").matches("[0-9a-f]{16}"))return false;
                String type=f.getString("type");
                boolean stop=false;
                if(type.equals("cmd")){
                    String op=f.getString("op");
                    if(!op.matches("restart|start|move|ai|pause|resume|end|stop|set_home|return_home|jog|gripper|plan|execute|sync|set_mode|plan_joints|run_joints|start_bridge|start_rviz"))return false;
                    stop=op.equals("stop");
                }else if(!type.equals("hello")&&!type.equals("ping"))return false;
                byte[] frame=(text+"\n").getBytes(StandardCharsets.US_ASCII);
                if(stop){p.queue.clear();return p.queue.offerFirst(frame);}
                return p.queue.offerLast(frame);
            }catch(Exception e){return false;}
        }
    }
    private final class Port implements Runnable {
        final java.net.Socket socket=new java.net.Socket();
        final LinkedBlockingDeque<byte[]> queue=new LinkedBlockingDeque<>(8);
        volatile boolean running=true;

        void publish(String kind,String text){
            main.post(()->{if(port==this && running)event(kind,text);});
        }
        @Override public void run(){
            boolean opened=false;
            try(java.net.Socket client=socket){
                if(!running)return;
                client.connect(new java.net.InetSocketAddress("127.0.0.1",8765),3000);
                client.setTcpNoDelay(true);
                client.setSoTimeout(30);
                java.io.InputStream in=client.getInputStream();
                java.io.OutputStream out=client.getOutputStream();
                opened=true;
                publish("open","USB · ADB Reverse");
                byte[] buf=new byte[2048];
                Lines lines=new Lines();
                while(running&&port==this){
                    byte[] frame=queue.poll();
                    if(frame!=null)out.write(frame);
                    int n;
                    try{n=in.read(buf);}
                    catch(java.net.SocketTimeoutException timeout){continue;}
                    if(n<0)break;
                    for(int i=0;i<n;i++){
                        String line=lines.feed(buf[i]&255);
                        if(line!=null)publish("line",line);
                    }
                }
            }catch(java.io.IOException ignored){
                // Connection errors require explicit reconnection.
            }finally{
                final String message=opened?"USB link lost. Check laptop listener.":"Start run_adb.sh and check USB debugging";
                main.post(()->{if(port==this)failed(message);});
            }
        }
    }
}
