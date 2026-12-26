package com.robot999.dgps;

interface RadioSink {
    void status(String text);
    void sample(FusionEngine.Source source, long ns, double meters, double sigma);
    default void bearing(long ns, double meters, double sigma, double[] deviceRay) {
        sample(FusionEngine.Source.UWB,ns,meters,sigma);
    }
}
