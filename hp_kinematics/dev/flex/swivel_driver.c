// Batched probe of swivel_pulley.h for test_swivel.py: length, exit, turn factor, plane normal.
#include <stdio.h>
#include "../../include/swivel_pulley.h"
int main(){
    double e[3],a[3],r,p[3],x[3],n[3];
    while(scanf("%lf %lf %lf %lf %lf %lf %lf %lf %lf %lf",e,e+1,e+2,a,a+1,a+2,&r,p,p+1,p+2)==10){
        double L=hp_swivel_length(e,a,r,p,x), k=hp_swivel_turn(e,a,r,p,x,n);
        printf("%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n",L,x[0],x[1],x[2],k,n[0],n[1],n[2]);
    }
}
