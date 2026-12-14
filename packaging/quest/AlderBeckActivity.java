package org.de_xr.alderbeck;

import android.util.Log;
import java.io.IOException;
import org.libsdl.app.SDLActivity;

public final class AlderBeckActivity extends SDLActivity {
    @Override
    protected String[] getLibraries() {
        return new String[]{"c++_shared", "SDL2", "openxr_loader", "vhunt"};
    }

    @Override
    protected String getMainSharedObject() {
        return getApplicationInfo().nativeLibraryDir + "/libvhunt.so";
    }

    @Override
    protected String[] getArguments() {
        // SDL invokes getArguments() on its game thread right before SDL_main starts.
        try {
            GameAssets.prepare(this);
        } catch (IOException error) {
            Log.e("AlderBeck", "Could not extract game assets", error);
        }
        return new String[]{"--xr"};
    }
}
