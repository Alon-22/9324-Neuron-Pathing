package com.qualcomm.robotcore.util;
public class Range { public static double clip(double x,double min,double max){return Math.max(min,Math.min(max,x));} }