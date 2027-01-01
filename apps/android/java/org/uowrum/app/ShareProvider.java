package org.uowrum.app;

import android.content.ClipData;
import android.content.ContentProvider;
import android.content.ContentValues;
import android.content.Context;
import android.content.Intent;
import android.database.Cursor;
import android.database.MatrixCursor;
import android.net.Uri;
import android.os.ParcelFileDescriptor;
import android.provider.OpenableColumns;
import java.io.File;
import java.io.FileNotFoundException;

/** Hands packed projects over to other applications, only for reading and only those chosen by the user. */
public final class ShareProvider extends ContentProvider {
    static File folder(Context c) { return new File(c.getCacheDir(),"shared"); }

    static Intent send(Context c,File file) {
        Uri uri=new Uri.Builder().scheme("content").authority("org.uowrum.app.share").appendPath(file.getName()).build();
        Intent intent=new Intent(Intent.ACTION_SEND).setType("application/octet-stream").putExtra(Intent.EXTRA_STREAM,uri)
            .addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
        intent.setClipData(ClipData.newRawUri(file.getName(),uri));
        return Intent.createChooser(intent,file.getName());
    }

    private File file(Uri uri) throws FileNotFoundException {
        String name=uri.getLastPathSegment();
        if (uri.getPathSegments().size()!=1 || name==null || name.contains("/") || name.startsWith(".")) throw new FileNotFoundException();
        return new File(folder(getContext()),name);
    }

    @Override public boolean onCreate() { return true; }
    @Override public ParcelFileDescriptor openFile(Uri uri,String mode) throws FileNotFoundException {
        if (!mode.equals("r")) throw new FileNotFoundException(mode);
        return ParcelFileDescriptor.open(file(uri),ParcelFileDescriptor.MODE_READ_ONLY);
    }
    @Override public Cursor query(Uri uri,String[] columns,String where,String[] values,String order) {
        String[] wanted=columns==null?new String[]{OpenableColumns.DISPLAY_NAME,OpenableColumns.SIZE}:columns;
        MatrixCursor table=new MatrixCursor(wanted);
        try {
            File f=file(uri);
            Object[] row=new Object[wanted.length];
            for (int i=0;i<row.length;++i) row[i]=OpenableColumns.DISPLAY_NAME.equals(wanted[i])?f.getName():OpenableColumns.SIZE.equals(wanted[i])?(Object)f.length():null;
            table.addRow(row);
        } catch (FileNotFoundException e) {
            // An empty table.
        }
        return table;
    }
    @Override public String getType(Uri uri) { return "application/octet-stream"; }
    @Override public Uri insert(Uri uri,ContentValues values) { throw new UnsupportedOperationException(); }
    @Override public int update(Uri uri,ContentValues values,String where,String[] arguments) { throw new UnsupportedOperationException(); }
    @Override public int delete(Uri uri,String where,String[] arguments) { throw new UnsupportedOperationException(); }
}
