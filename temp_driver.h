
#ifndef temp_driver_h
#define temp_driver_h


#include "Arduino.h"


class temp_driver

{
public:
    /**
    Get motor pin values
     */
    temp_driver( int pPWMw_R, int pPWMw_L);

  

    /**
     * control motor
     */
    void rise_R(int value);

    void rise_L(int value);

    void kill_all();
  
	
private:

	int _ppwmw_r;
	
	int _ppwmw_L;

   
	

};

#endif
