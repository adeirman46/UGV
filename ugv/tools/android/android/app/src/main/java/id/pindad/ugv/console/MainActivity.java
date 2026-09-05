package id.pindad.ugv.console;

import android.os.Bundle;
import android.view.View;
import android.view.WindowManager;

import com.getcapacitor.BridgeActivity;

public class MainActivity extends BridgeActivity {

    @Override
    public void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        // The screen must not sleep while someone is driving. Android's default
        // timeout is a minute or two, and it does not care that a vehicle is
        // moving — the operator would lose the camera mid-manoeuvre and have to
        // wake the device before they could stop.
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);

        // Immersive: the camera view is the instrument, and a status bar across
        // the top of it is a strip of the world the operator cannot see.
        // Swiping from an edge brings the bars back temporarily, which is what
        // STICKY means — they never steal a touch meant for the joystick.
        getWindow().getDecorView().setSystemUiVisibility(
            View.SYSTEM_UI_FLAG_LAYOUT_STABLE
          | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION
          | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
          | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
          | View.SYSTEM_UI_FLAG_FULLSCREEN
          | View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY);
    }
}
