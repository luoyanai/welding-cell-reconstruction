"""Original synthetic ambience, assembly accents and welding sound; no external recordings."""
from pathlib import Path
import numpy as np
from scipy.signal import butter,sosfilt
from scipy.io.wavfile import write
b=Path(__file__).resolve().parent;sr=48000;duration=42.;t=np.arange(round(sr*duration))/sr;rng=np.random.default_rng(1729);audio=np.zeros((len(t),2),np.float64)
def fade(x):return np.clip(x,0,1)**2*(3-2*np.clip(x,0,1))
# Restrained low drone with an open fifth and subtle stereo modulation.
for k,f in enumerate([55.,110.,164.8138,220.]):
 for ch in range(2):audio[:,ch]+=(.009 if k==0 else .0035)*np.sin(2*np.pi*f*t+.18*np.sin(2*np.pi*(.06+k*.013)*t+ch*.8))
air=sosfilt(butter(2,[1400,6500],btype='bandpass',fs=sr,output='sos'),rng.normal(size=(len(t),2)),axis=0);audio+=air*.0015
for start in [.5,2.7,4.5,7.,18.,31.]:
 u=t-start;env=np.where((u>=0)&(u<1.1),np.sin(np.pi*np.clip(u/1.1,0,1))**2,0)
 audio+=air*(env*.018)[:,None]
for i in range(10):
 start=8.2+i*.39;u=np.maximum(0,t-start);env=np.where(t>=start,np.exp(-u*16),0);ping=(np.sin(2*np.pi*160*u)+.15*np.sin(2*np.pi*970*u))*env*.014
 audio+=ping[:,None]*np.array([.85 if i%2 else 1.,1. if i%2 else .85])
# Arc starts at film second 19; the noise envelope follows the planned welding interval.
env=fade((t-19.)/.10)*fade((29.935-t)/.15)
noise=sosfilt(butter(2,[280,8500],btype='bandpass',fs=sr,output='sos'),rng.normal(size=len(t)))
arc=.035*noise*(.75+.25*np.sin(2*np.pi*97*t))+.008*np.sin(2*np.pi*100*t)
for ch in range(2):audio[:,ch]+=arc*env*(.95 if ch==0 else 1.)
for start in rng.uniform(19.,29.8,50):
 u=np.maximum(0,t-start);env=np.where(t>=start,np.exp(-u*700),0);audio+=(noise*env*.045)[:,None]
audio*= (fade(t/1.1)*fade((duration-t)/1.6))[:,None];audio=np.tanh(audio*3)*.8;write(b/'soundtrack.wav',sr,(np.clip(audio,-1,1)*32767).astype(np.int16));print('Original stereo soundtrack',duration,'seconds')
