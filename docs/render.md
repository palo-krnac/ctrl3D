# Render

**Final Render** (Render tab) makes a photorealistic picture of the model as it is turned in the 3D window. It is path traced: light bounces between the surfaces, so shadows are soft, metal mirrors its surroundings and corners darken by themselves.

- It works in the background and clears up as it goes. **Stop** ends it; the picture so far can be saved.
- **Quality** is the number of samples for a pixel: 16, 64, 256 or 1024. **Smooth grain** gives a clean picture after a few dozen.
- **Size**: as the window, 1280 × 720, 1920 × 1080 or 3840 × 2160.
- **Lights**: a studio with three lights placed by the view, daylight with sun, an overcast sky or one lamp from the side, with brightness, direction, height and softness of the shadows.
- **Background**: studio, one colour, a blend of two, sky and ground, or none. With a colour only the shadow stays on the floor; without a background the PNG is transparent and keeps the shadow.
- **Floor with shadow** and **Perspective** can be switched off.
- Surfaces come from the material: metals shine, plastics are duller, rubber and wood are matt. Glass, insulating glass, acrylic and polycarbonate let light through and bend it. In an assembly every component has the finish of its own material; a metal with a colour of its own counts as painted.

The processor does the work, on all its cores, so large pictures in high quality take minutes. There are no textures, no frosted glass and no caustics.

Over MCP: `render`.
