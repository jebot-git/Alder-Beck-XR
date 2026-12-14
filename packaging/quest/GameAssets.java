package org.de_xr.alderbeck;

import android.content.Context;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.file.Files;
import java.util.Arrays;

final class GameAssets {
    static void prepare(Context context) throws IOException {
        byte[] revision;
        try (InputStream stream = context.getAssets().open("game/revision.txt");
             ByteArrayOutputStream bytes = new ByteArrayOutputStream()) {
            byte[] buffer = new byte[1024];
            int n;
            while ((n = stream.read(buffer)) != -1) {
                bytes.write(buffer, 0, n);
            }
            revision = bytes.toByteArray();
        }
        File assetsRoot = new File(context.getFilesDir(), "assets");
        File marker = new File(assetsRoot, "revision.txt");
        if (!marker.isFile() || !Arrays.equals(revision, Files.readAllBytes(marker.toPath()))) {
            if (marker.exists()) marker.delete();
            copyTree(context, "game", assetsRoot);
            if (!assetsRoot.isDirectory() && !assetsRoot.mkdirs()) {
                throw new IOException("Cannot create " + assetsRoot);
            }
            Files.write(marker.toPath(), revision);
        }
    }

    private static void copyTree(Context context, String assetPath, File dest) throws IOException {
        if (assetPath.equals("game/revision.txt")) return;
        String[] children = context.getAssets().list(assetPath);
        if (children != null && children.length > 0) {
            if (!dest.isDirectory() && !dest.mkdirs()) {
                throw new IOException("Cannot create " + dest);
            }
            for (String child : children) {
                copyTree(context, assetPath + "/" + child, new File(dest, child));
            }
        } else {
            File parent = dest.getParentFile();
            if (parent != null && !parent.isDirectory() && !parent.mkdirs()) {
                throw new IOException("Cannot create " + parent);
            }
            try (InputStream input = context.getAssets().open(assetPath);
                 OutputStream output = new FileOutputStream(dest)) {
                byte[] buffer = new byte[65536];
                int count;
                while ((count = input.read(buffer)) != -1) {
                    output.write(buffer, 0, count);
                }
            }
        }
    }
}
