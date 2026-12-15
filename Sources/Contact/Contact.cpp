#include "../../Includes/Contact/Contact.h"

#include "../../Includes/Solids/Sphere.h"
#include "../../Includes/Solids/Plan.h"
#include "../../Includes/Solids/PlanR.h"
#include "../../Includes/Solids/Cone.h"
#include "../../Includes/Solids/Elbow.h"
#include "../../Includes/Elongations/Elongation.h"
#include "../../Includes/Solids/Body.h"

#include <cmath>

Contact::Contact() noexcept :
type(Type::None), Stick(0), px(0), py(0),	pz(0), delta(0),	sa(nullptr),	sb(nullptr),	ba(nullptr),bb(nullptr), nba(-9), nbb(-9), pa(nullptr),
par(nullptr), cn(nullptr), ew(nullptr) {}

Contact::~Contact() noexcept {}

void Contact::TimeStepInitialization() noexcept {
	type = Type::None;
	Stick = 0;
	px = 0;
	py = 0;
	pz = 0;
	delta = 0;
	sa = nullptr;
	sb = nullptr;
	pa = nullptr;
	par = nullptr;
	cn = nullptr;
	ew = nullptr;
	xsi.Reset();
}

void Contact::inFile(FILE *ft) noexcept {
    fprintf(ft,"Contact : type = %d\n",static_cast<int>(type));
	switch (type) {
		case Type::SphereSphere:
			if(sa) fprintf(ft,"Sph : %d\n",sa->Num());
			if(sb) fprintf(ft,"Sph : %d\n",sb->Num());
			break;
		case Type::SpherePlan:
			if(sa) fprintf(ft,"Sph : %d\n",sa->Num());
			if(pa) fprintf(ft,"Plan : %d\n",pa->Numero());
			break;
		default:
			break;
	}
    fprintf(ft,"\n");
}

void Contact::Display() const noexcept {
	printf("Contact : type = %d\n",static_cast<int>(type));
	switch (type) {
		case Type::SphereSphere:
			if(sa) printf("Sph : %d\n",sa->Num());
			if(sb) printf("Sph : %d\n",sb->Num());
			break;
		case Type::SpherePlan:
			if(sa) printf("Sph : %d\n",sa->Num());
			if(pa) printf("Plan : %d\n",pa->Numero());
			break;
		default:
			break;
	}
  printf("\n");
	printf("F = (%e,%e,%e)\n",Fx,Fy,Fz);
}

bool Contact::ExportIds(int &numA, int &numB) const noexcept {
	switch(type){
		case Type::SphereSphere:  numA = sa->Num(); numB = sb->Num();     return true;  // 0
		case Type::SphereBody:    numA = sa->Num(); numB = bb->Num();     return true;  // 10
		case Type::BodyBody:      numA = ba->Num(); numB = bb->Num();     return true;  // 20
		case Type::SpherePlan:    numA = sa->Num(); numB = pa->Numero();  return true;  // 1
		case Type::BodyPlan:      numA = ba->Num(); numB = pa->Numero();  return true;  // 11
		case Type::SpherePlanR:   numA = sa->Num(); numB = par->Numero(); return true;  // 2
		case Type::BodyPlanR:     numA = ba->Num(); numB = par->Numero(); return true;  // 12
		case Type::SphereCone:    numA = sa->Num(); numB = cn->Numero();  return true;  // 3
		case Type::BodyCone:      numA = ba->Num(); numB = cn->Numero();  return true;  // 13
		case Type::SphereElbow:   numA = sa->Num(); numB = ew->numero;    return true;  // 4
		case Type::BodyElbow:     numA = ba->Num(); numB = ew->numero;    return true;  // 14
		default:
			return false;
	}
}

// Colonnes : type numA numB px py pz delta Stick nx ny nz tx ty tz Fx Fy Fz
// F = (Fax, Fay, Faz) : force réellement appliquée à l'objet A (sphère pour les contacts avec une paroi)
bool Contact::WriteOutFileDetails(FILE *ft) const noexcept {
	int numA, numB;
	if(!ExportIds(numA, numB))
		return false;
	fprintf(ft,"%d\t%d\t%d\t%e\t%e\t%e\t%e\t%d\t%e\t%e\t%e\t%e\t%e\t%e\t%e\t%e\t%e\n",
			static_cast<int>(type),numA,numB,px,py,pz,delta,Stick,nx,ny,nz,tx,ty,tz,Fax,Fay,Faz);
	return true;
}

// Enregistrement binaire de 68 octets (ordre natif, little-endian sur x86/ARM) :
// int32 type, numA, numB, Stick ; float32 px py pz delta nx ny nz tx ty tz Fx Fy Fz
bool Contact::WriteOutFileBinary(FILE *ft) const noexcept {
	int32_t ids[4];
	int numA, numB;
	if(!ExportIds(numA, numB))
		return false;
	ids[0] = static_cast<int32_t>(type);
	ids[1] = numA;
	ids[2] = numB;
	ids[3] = Stick;
	const float values[13] = {
		static_cast<float>(px), static_cast<float>(py), static_cast<float>(pz),
		static_cast<float>(delta),
		static_cast<float>(nx), static_cast<float>(ny), static_cast<float>(nz),
		static_cast<float>(tx), static_cast<float>(ty), static_cast<float>(tz),
		static_cast<float>(Fax), static_cast<float>(Fay), static_cast<float>(Faz)};
	fwrite(ids, sizeof(int32_t), 4, ft);
	fwrite(values, sizeof(float), 13, ft);
	return true;
}



