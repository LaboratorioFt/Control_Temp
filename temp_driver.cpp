
#include "Arduino.h"
#include "temp_driver.h"


// -- constructor
temp_driver::temp_driver( int pPWMw_R, int pPWMw_L)
{
    // -- pins defined
   
	_ppwmw_r =pPWMw_R;
	
	_ppwmw_L =pPWMw_L;

	pinMode(this->_ppwmw_r, OUTPUT);
		
	pinMode(this->_ppwmw_L, OUTPUT);
		

}




// -- the draw function
void temp_driver::rise_R(int value) {

	analogWrite(_ppwmw_r,value);
	
	analogWrite(_ppwmw_L,0);
	}

void temp_driver::rise_L(int value) {

	analogWrite(_ppwmw_L,value);
	
	analogWrite(_ppwmw_r,0);
	}

void temp_driver::kill_all() {

	analogWrite(_ppwmw_L,0);
	
	analogWrite(_ppwmw_r,0);
	}

