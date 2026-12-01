/*
 * @Document: PinChangeInt.h
 * @Projet: SAE3-2 Robot Auto-équilibré
 * @Gestion des modes de fonctionnement
 */

enum FUNCTION_MODE
{
  IDLE,
  OBSTACLE,
} function_mode = IDLE;

enum MOTION_MODE
{
  STANDBY,
  FORWARD,
  BACKWARD,
  TURNLEFT,
  TURNRIGHT,
  STOP,
  START,
} motion_mode = START;
