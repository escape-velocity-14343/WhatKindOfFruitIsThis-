package com.qualcomm.hardware.lynx;

import ducksim.Hub;

public final class LynxModule {
    public enum BulkCachingMode { OFF, AUTO, MANUAL }
    private final Hub hub;
    public LynxModule(Hub hub) { this.hub = hub; }
    public void setBulkCachingMode(BulkCachingMode mode) { hub.setCacheMode(Hub.Cache.valueOf(mode.name())); }
    public void clearBulkCache() { hub.clearBulkCache(); }
}
