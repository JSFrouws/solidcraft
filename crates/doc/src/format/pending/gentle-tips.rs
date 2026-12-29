//! A manufacturing operation may hold `gentle_tips` (cutting thin, sharp tips on passes of their
//! own, with the limits, depth step and feeds), and a setup `fibre_deg` (the direction of the
//! stock's fibre). Neither is written unless it is set: an older design has none, and its toolpaths
//! stay as they were. The last release refuses a design with a manufacturing model already (the
//! newer format number).
