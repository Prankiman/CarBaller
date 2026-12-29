# Sound effects

Sources: [ItsBranK/RocketLeague-Audio](https://github.com/ItsBranK/RocketLeague-Audio)
(Rocket League audio dump, upstream license in LICENSE.upstream — The Unlicense, public domain),
except `flip_reset.wav` which is an original two-peak sci-fi charging cue synthesised
for this project (no upstream source).

All outputs are PCM s16le WAV at the source's native rate/channels (48 kHz).

| file | source path in that repo | processing |
|---|---|---|
| boost.wav | Boosts/SFX_Boost_Alpha/SFX_Boost_Alpha_0003.ogg | decoded to 48 kHz stereo, 5 ms (240-sample) equal-power loop crossfade |
| motor.wav | Motors/SFX_Motor_MuscleCar02/SFX_Motor_MuscleCar02_0001.ogg | decoded to 48 kHz stereo, 25 ms equal-power loop crossfade, peak-normalized to 0.95 |
| thud.wav | Uncategorized/SFX_Impacts/SFX_Impacts_0722.ogg | decoded to 48 kHz stereo, 70 ms fade-out (from 0.47 s), peak-normalized to 0.95 |
| jump.wav | Uncategorized/SFX_Car_Movements/SFX_Car_Movements_0001.ogg | trimmed to first 0.75 s, 150 ms fade-out (from 0.60 s), mono -> 48 kHz stereo, peak raised +3.45 dB to 0.95 |
| flip.wav | Uncategorized/SFX_Car_Movements/SFX_Car_Movements_0015.ogg | decoded to 48 kHz stereo, peak-normalized to 0.95 |
| flip_reset.wav | (synthesised in-house) | 48 kHz stereo, two rising charge peaks (0.02 s and 0.17 s), peak-normalized to 0.95 |
| supersonic.wav | Uncategorized/SFX_VehicleElements/SFX_VehicleElements_0001.ogg | cropped to first 0.50 s, 100 ms fade-out (from 0.40 s), peak-normalized to 0.95 |
| menu.wav | UserInterface/SFX_UI_MainMenu/SFX_UI_MainMenu_0032.ogg | trimmed to first 0.10 s, 10 ms fade-out (from 0.09 s) |

`thud.wav` plays for both ball-vs-arena impacts and car-vs-ball hits;
`jump.wav` plays for ground and double jumps;
`flip.wav` plays for flips/dodges;
`flip_reset.wav` plays when a flip reset is earned off the ball;
`supersonic.wav` plays once on the tick the car first reaches max velocity.
Every one of these buses has its own level in Settings > Sound's mixer.
