// Fault manager API and fault codes.
// Module: #10   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef FAULTS_H
#define FAULTS_H

//000 and 111 can never happen in a healthy motor. 
//Seeing one means a sensor is unplugged or its pull-up is missing. Treat it as a fault for the faults module (#10).

// current sense:
// Trap: decide what offset_out holds on failure, and write it down in a header comment. Either leave it untouched or fill it anyway. 
// Whichever you pick, the caller must not arm the motor when this returns false, and that becomes a fault in faults.c.

#endif // FAULTS_H
